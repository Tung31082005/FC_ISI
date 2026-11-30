use crate::state::FlightState;
use crate::telemetry::crsf::CrsfParser;
use crate::telemetry::mavlink_v2::{
    apply_mavlink_msg, encode_cli_command_to_mavlink, encode_heartbeat, MavlinkV2Parser,
};
use crate::telemetry::parser::TelemetryParser;
use crossbeam_channel::{Receiver, Sender};
use std::io::Write;
use std::net::{SocketAddr, UdpSocket};
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::Arc;
use std::thread;
use std::time::{Duration, Instant};

pub const WIFI_UDP_PORT_LABEL: &str = "WIFI UDP (:14550)";

/// Serial connection control messages
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum SerialControl {
    Connect { port: String, baud_rate: u32 },
    Disconnect,
    Rescan,
}

/// Returns true if the serial port belongs to a Pixhawk / PX4 / STM32 Virtual COM device.
pub fn is_pixhawk_port(p: &serialport::SerialPortInfo) -> bool {
    if let serialport::SerialPortType::UsbPort(usb) = &p.port_type {
        if usb.vid == 0x26AC || usb.vid == 0x0483 {
            return true;
        }
        if let Some(ref prod) = usb.product {
            let l = prod.to_lowercase();
            if l.contains("pixhawk")
                || l.contains("px4")
                || l.contains("fmu")
                || l.contains("stm32 virtual com")
                || l.contains("stmicroelectronics")
            {
                return true;
            }
        }
    }
    let name_lower = p.port_name.to_lowercase();
    name_lower.contains("stm32") || name_lower.contains("pixhawk")
}

/// Helper function to intelligently prioritize Pixhawk / USB serial ports over legacy motherboard headers
pub fn prioritize_serial_ports(ports: Vec<serialport::SerialPortInfo>) -> Vec<String> {
    // Only auto-detect real USB serial/CDC adapters (excludes Windows Bluetooth/legacy COM ports)
    let mut candidates: Vec<serialport::SerialPortInfo> = ports
        .into_iter()
        .filter(|p| matches!(p.port_type, serialport::SerialPortType::UsbPort(_)))
        .collect();
    candidates.sort_by(|a, b| {
        let a_is_pixhawk = is_pixhawk_port(a);
        let b_is_pixhawk = is_pixhawk_port(b);

        let a_is_usb = matches!(&a.port_type, serialport::SerialPortType::UsbPort(_));
        let b_is_usb = matches!(&b.port_type, serialport::SerialPortType::UsbPort(_));

        b_is_pixhawk.cmp(&a_is_pixhawk)
            .then_with(|| b_is_usb.cmp(&a_is_usb))
            .then_with(|| {
                // Higher COM port numbers typically correspond to USB virtual COM ports on Windows
                let a_num = a.port_name.trim_start_matches(|c: char| !c.is_numeric()).parse::<u32>().unwrap_or(0);
                let b_num = b.port_name.trim_start_matches(|c: char| !c.is_numeric()).parse::<u32>().unwrap_or(0);
                b_num.cmp(&a_num)
            })
    });

    candidates.into_iter().map(|p| p.port_name).collect()
}

/// High-speed, zero-latency serial reader for Pixhawk telemetry with dynamic COM port management,
/// intelligent Pixhawk hardware port auto-detection, seamless reboot recovery, and dedicated CLI streaming.
pub struct SerialReader {
    running: Arc<AtomicBool>,
}

impl SerialReader {
    pub fn new() -> Self {
        Self {
            running: Arc::new(AtomicBool::new(true)),
        }
    }

    /// Spawns background thread scanning COM ports with zero-backlog queue jumping,
    /// dynamic connection management, and dedicated CLI streaming.
    pub fn start(
        &self,
        tx_state: Sender<FlightState>,
        tx_cli: Sender<String>,
        rx_cmd: Receiver<String>,
        rx_ctrl: Receiver<SerialControl>,
        tx_ports: Sender<Vec<String>>,
    ) {
        let running = self.running.clone();

        thread::spawn(move || {
            let mut state = FlightState::default();
            let mut current_baud: u32 = 57600;
            let mut target_port: Option<String>;
            let mut last_successful_port: Option<String> = None;
            let mut manual_disconnect = false;

            // Helper to scan available ports, prioritize Pixhawk, and broadcast to tx_ports
            let scan_and_broadcast = |tx: &Sender<Vec<String>>| -> Vec<String> {
                let raw_ports = serialport::available_ports().unwrap_or_default();
                let mut port_names = prioritize_serial_ports(raw_ports);
                if !port_names.iter().any(|p| p == WIFI_UDP_PORT_LABEL) {
                    port_names.push(WIFI_UDP_PORT_LABEL.to_string());
                }
                let _ = tx.send(port_names.clone());
                port_names
            };

            let pick_auto_usb_port = |ports: &[String]| -> Option<String> {
                let raw = serialport::available_ports().unwrap_or_default();
                let mut pixhawk_names: Vec<String> = raw
                    .into_iter()
                    .filter(|p| is_pixhawk_port(p))
                    .map(|p| p.port_name)
                    .collect();
                pixhawk_names.retain(|name| ports.contains(name));
                pixhawk_names.into_iter().next()
            };

            // Initial port scan prioritizing Pixhawk USB CDC
            let initial_ports = scan_and_broadcast(&tx_ports);
            target_port = pick_auto_usb_port(&initial_ports);

            // Initial disconnected state broadcast
            state.connected = false;
            let _ = tx_state.send(state.clone());

            while running.load(Ordering::Relaxed) {
                // 1. Process control commands received while disconnected
                while let Ok(ctrl) = rx_ctrl.try_recv() {
                    match ctrl {
                        SerialControl::Connect { port, baud_rate } => {
                            log::info!("Connecting via control: {} @ {}", port, baud_rate);
                            if port == "AUTO" {
                                let available = scan_and_broadcast(&tx_ports);
                                target_port = pick_auto_usb_port(&available);
                            } else {
                                target_port = Some(port);
                            }
                            current_baud = baud_rate;
                            manual_disconnect = false;
                        }
                        SerialControl::Disconnect => {
                            log::info!("Explicit disconnect commanded");
                            manual_disconnect = true;
                            target_port = None;
                        }
                        SerialControl::Rescan => {
                            log::info!("Rescan ports commanded");
                            let _ = scan_and_broadcast(&tx_ports);
                        }
                    }
                }

                // If not manually disconnected and no target port, scan and auto-select Pixhawk USB
                if !manual_disconnect && target_port.is_none() {
                    let available = scan_and_broadcast(&tx_ports);
                    // If we previously had a successful port and it still exists, re-target it
                    if let Some(ref prev) = last_successful_port {
                        if available.contains(prev) {
                            target_port = Some(prev.clone());
                        } else {
                            target_port = pick_auto_usb_port(&available);
                        }
                    } else {
                        target_port = pick_auto_usb_port(&available);
                    }
                }

                // 2. Attempt connection if a target port is selected
                if let (false, Some(port_name)) = (manual_disconnect, target_port.clone()) {
                    if port_name == WIFI_UDP_PORT_LABEL {
                        log::info!("Opening WiFi MAVLink v2 UDP listener on 0.0.0.0:14550");
                        match UdpSocket::bind("0.0.0.0:14550") {
                            Ok(socket) => {
                                let _ = socket.set_read_timeout(Some(Duration::from_millis(50)));
                                state.connected = true;
                                state.port_name = port_name.clone();
                                state.baud_rate = 921600;
                                state.imu_rate_hz = 0;
                                last_successful_port = Some(port_name.clone());
                                let _ = tx_state.send(state.clone());
                                let _ = tx_cli.send("[WIFI] Listening MAVLink v2 UDP on :14550 (ESP32 AP 192.168.4.1:14550)".to_string());

                                let mut peer_addr: SocketAddr = "192.168.4.1:14550".parse().unwrap();
                                let mut mav_parser = MavlinkV2Parser::new();
                                let mut tx_seq: u8 = 0;
                                let mut udp_buf = [0u8; 2048];
                                let mut att_packets: u32 = 0;
                                let mut rate_timer = Instant::now();
                                let mut bcast_timer = Instant::now();
                                let mut hb_timer = Instant::now() - Duration::from_secs(2);

                                while running.load(Ordering::Relaxed) {
                                    let mut should_break = false;
                                    while let Ok(ctrl) = rx_ctrl.try_recv() {
                                        match ctrl {
                                            SerialControl::Disconnect => {
                                                manual_disconnect = true;
                                                target_port = None;
                                                should_break = true;
                                            }
                                            SerialControl::Connect { port, baud_rate } => {
                                                if port != port_name {
                                                    if port == "AUTO" {
                                                        let available = scan_and_broadcast(&tx_ports);
                                                        target_port = pick_auto_usb_port(&available);
                                                    } else {
                                                        target_port = Some(port);
                                                    }
                                                    current_baud = baud_rate;
                                                    manual_disconnect = false;
                                                    should_break = true;
                                                }
                                            }
                                            SerialControl::Rescan => {
                                                let _ = scan_and_broadcast(&tx_ports);
                                            }
                                        }
                                    }
                                    if should_break {
                                        break;
                                    }

                                    while let Ok(cmd_str) = rx_cmd.try_recv() {
                                        let cmd_trim = cmd_str.trim();
                                        if let Some(pkt) = encode_cli_command_to_mavlink(cmd_trim, &mut tx_seq) {
                                            let _ = socket.send_to(&pkt, peer_addr);
                                        } else if !cmd_trim.eq_ignore_ascii_case("act_list") {
                                            let _ = tx_cli.send(format!(
                                                "[WIFI] Unsupported over MAVLink UDP: '{}' (supported: param_list, param_set, param_save, arm, disarm)",
                                                cmd_trim
                                            ));
                                        }
                                    }

                                    if hb_timer.elapsed() >= Duration::from_secs(1) {
                                        let hb = encode_heartbeat(255, 190, &mut tx_seq);
                                        let _ = socket.send_to(&hb, peer_addr);
                                        hb_timer = Instant::now();
                                    }

                                    let mut state_dirty = false;
                                    match socket.recv_from(&mut udp_buf) {
                                        Ok((n, src_addr)) => {
                                            peer_addr = src_addr;
                                            for &b in &udp_buf[..n] {
                                                if let Some(msg) = mav_parser.parse_char(b) {
                                                    apply_mavlink_msg(&msg, &mut state, &tx_cli, &mut att_packets);
                                                    state_dirty = true;
                                                }
                                            }
                                        }
                                        Err(ref e)
                                            if e.kind() == std::io::ErrorKind::WouldBlock
                                                || e.kind() == std::io::ErrorKind::TimedOut => {}
                                        Err(e) => {
                                            log::warn!("UDP recv error: {}", e);
                                            break;
                                        }
                                    }

                                    let elapsed = rate_timer.elapsed();
                                    if elapsed >= Duration::from_secs(1) {
                                        let secs = elapsed.as_secs_f32().max(0.1);
                                        state.imu_rate_hz = ((att_packets as f32) / secs).round() as u32;
                                        att_packets = 0;
                                        rate_timer = Instant::now();
                                        state_dirty = true;
                                    }

                                    if state_dirty || bcast_timer.elapsed() >= Duration::from_millis(200) {
                                        let _ = tx_state.send(state.clone());
                                        bcast_timer = Instant::now();
                                    }
                                }

                                state.connected = false;
                                state.imu_rate_hz = 0;
                                let _ = tx_state.send(state.clone());
                                continue;
                            }
                            Err(e) => {
                                log::warn!("Failed to bind UDP 0.0.0.0:14550: {}", e);
                                state.connected = false;
                                let _ = tx_state.send(state.clone());
                            }
                        }
                        thread::sleep(Duration::from_millis(500));
                        continue;
                    }

                    log::info!("Attempting connection to {} @ {} baud", port_name, current_baud);
                    state.port_name = port_name.clone();
                    state.baud_rate = current_baud;

                    // 250ms timeout gives Windows USB CDC driver ample margin for WriteFile without blocking reads
                    match serialport::new(&port_name, current_baud)
                        .timeout(Duration::from_millis(250))
                        .open()
                    {
                        Ok(mut port) => {
                            let _ = port.write_data_terminal_ready(true);
                            let _ = port.write_request_to_send(true);
                            log::info!("Successfully connected to {}", port_name);
                            state.connected = true;
                            let _ = tx_state.send(state.clone());

                            let mut received_any_byte = false;
                            let mut read_buf = [0u8; 2048];
                            let mut line_accumulator = String::with_capacity(4096);
                            let mut crsf_parser = CrsfParser::new();
                            let mut last_cmd_time = std::time::Instant::now() - Duration::from_millis(100);
                            let mut consecutive_write_timeouts = 0;

                            'stream: while running.load(Ordering::Relaxed) {
                                // Check for dynamic control messages
                                while let Ok(ctrl) = rx_ctrl.try_recv() {
                                    match ctrl {
                                        SerialControl::Disconnect => {
                                            log::info!("Cleanly disconnecting from {}", port_name);
                                            manual_disconnect = true;
                                            target_port = None;
                                            break 'stream;
                                        }
                                        SerialControl::Connect { port: new_port, baud_rate: new_baud } => {
                                            log::info!("Switching connection to {} @ {}", new_port, new_baud);
                                            if new_port == "AUTO" {
                                                let available = scan_and_broadcast(&tx_ports);
                                                target_port = available.first().cloned();
                                            } else {
                                                target_port = Some(new_port);
                                            }
                                            current_baud = new_baud;
                                            manual_disconnect = false;
                                            break 'stream;
                                        }
                                        SerialControl::Rescan => {
                                            let _ = scan_and_broadcast(&tx_ports);
                                        }
                                    }
                                }

                                // Pace outgoing commands (50ms minimum interval) so ChibiOS 50Hz cli_poll
                                // cleanly drains every command and never overflows USB OUT/IN endpoints.
                                // Avoid port.flush() (Win32 FlushFileBuffers stalls usbser.sys).
                                if last_cmd_time.elapsed() >= Duration::from_millis(50) {
                                    if let Ok(cmd) = rx_cmd.try_recv() {
                                        last_cmd_time = std::time::Instant::now();
                                        if let Err(e) = port.write_all(cmd.as_bytes()) {
                                            if e.kind() == std::io::ErrorKind::TimedOut || e.raw_os_error() == Some(121) {
                                                consecutive_write_timeouts += 1;
                                                log::warn!("Serial write transient timeout (os error 121) [{}/3]: {}", consecutive_write_timeouts, e);
                                                let _ = port.clear(serialport::ClearBuffer::All);
                                                if consecutive_write_timeouts >= 3 {
                                                    log::error!("Serial port wedged on {} after 3 timeouts. Triggering clean re-open...", port_name);
                                                    break 'stream;
                                                }
                                                thread::sleep(Duration::from_millis(50));
                                            } else {
                                                log::error!("Serial command write error: {} (triggering reconnect...)", e);
                                                if !received_any_byte {
                                                    target_port = None;
                                                }
                                                break 'stream;
                                            }
                                        } else {
                                            consecutive_write_timeouts = 0;
                                            log::info!("Dispatched serial command: {:?}", cmd);
                                        }
                                    }
                                }

                                // Read serial incoming bytes
                                match port.read(&mut read_buf) {
                                    Ok(n) if n > 0 => {
                                        if !received_any_byte {
                                            received_any_byte = true;
                                            last_successful_port = Some(port_name.clone());
                                        }
                                        if crsf_parser.feed(&read_buf[..n], &mut state) {
                                            let _ = tx_state.try_send(state.clone());
                                            line_accumulator.clear();
                                        } else {
                                            let chunk = String::from_utf8_lossy(&read_buf[..n]);
                                            line_accumulator.push_str(&chunk);

                                            // Find complete lines
                                            if line_accumulator.contains('\n') {
                                                let mut latest_valid_telemetry: Option<String> = None;

                                                while let Some(pos) = line_accumulator.find('\n') {
                                                    let raw_line = line_accumulator[..pos]
                                                        .trim_end_matches(['\r', '\n'])
                                                        .to_string();
                                                    line_accumulator = line_accumulator[pos + 1..].to_string();

                                                    match Self::classify_line(&raw_line) {
                                                        Some(LineClassification::Telemetry(telemetry_line)) => {
                                                            latest_valid_telemetry = Some(telemetry_line);
                                                        }
                                                        Some(LineClassification::CliResponse(cli_line)) => {
                                                            // Non-telemetry line -> CLI output from Pixhawk!
                                                            let _ = tx_cli.send(cli_line);
                                                        }
                                                        None => {}
                                                    }
                                                }

                                                // Parse ONLY the latest telemetry packet to eliminate backlog latency completely!
                                                if let Some(fresh_line) = latest_valid_telemetry {
                                                    if TelemetryParser::parse_line(&fresh_line, &mut state) {
                                                        let _ = tx_state.try_send(state.clone());
                                                    }
                                                }
                                            }
                                        }

                                        // Safety clamp on buffer size to prevent memory creep
                                        if line_accumulator.len() > 8192 {
                                            line_accumulator.clear();
                                        }
                                    }
                                    Ok(_) => {
                                        thread::sleep(Duration::from_micros(500));
                                    }
                                    Err(ref e) if e.kind() == std::io::ErrorKind::TimedOut => {
                                        // Non-blocking timeout, continue immediately
                                    }
                                    Err(e) => {
                                        log::warn!("Serial connection lost on {}: {} (re-enumerating...)", port_name, e);
                                        // On reboot or cable glitch, DO NOT discard target_port!
                                        // Keep target_port intact so it automatically reconnects to the SAME Pixhawk port!
                                        break 'stream;
                                    }
                                }
                            }
                        }
                        Err(e) => {
                            log::warn!("Waiting to connect to {}: {}", port_name, e);
                            // If port open failed and it's NOT the last successful port, allow auto-selection to try another
                            if last_successful_port.as_ref() != Some(&port_name) {
                                target_port = None;
                            }
                            thread::sleep(Duration::from_millis(800));
                        }
                    }
                }

                // Drain commands when disconnected so stale pulses do not buffer up
                while let Ok(dropped) = rx_cmd.try_recv() {
                    log::warn!("Serial port offline; dropped command: {:?}", dropped);
                }

                // Cleanly update connection state to false
                if state.connected {
                    state.connected = false;
                    let _ = tx_state.send(state.clone());
                }

                // Periodic scan and sleep while disconnected; wait up to 500ms on control channel
                match rx_ctrl.recv_timeout(Duration::from_millis(500)) {
                    Ok(ctrl) => {
                        match ctrl {
                            SerialControl::Connect { port, baud_rate } => {
                                log::info!("Connect commanded while idle: {} @ {}", port, baud_rate);
                                if port == "AUTO" {
                                    let available = scan_and_broadcast(&tx_ports);
                                    target_port = available.first().cloned();
                                } else {
                                    target_port = Some(port);
                                }
                                current_baud = baud_rate;
                                manual_disconnect = false;
                            }
                            SerialControl::Disconnect => {
                                log::info!("Disconnect commanded while idle");
                                manual_disconnect = true;
                                target_port = None;
                                last_successful_port = None;
                            }
                            SerialControl::Rescan => {
                                log::info!("Rescan commanded while idle");
                                let _ = scan_and_broadcast(&tx_ports);
                            }
                        }
                    }
                    Err(_) => {
                        // 500ms timeout elapsed -> background port scan
                        let _ = scan_and_broadcast(&tx_ports);
                    }
                }
            }
        });
    }

    /// Classifies a raw line into either a Telemetry packet or a CLI response string.
    /// Returns None if line is whitespace or empty.
    pub fn classify_line(line: &str) -> Option<LineClassification> {
        let trimmed = line.trim();
        if trimmed.is_empty() {
            None
        } else if trimmed.starts_with('[') && trimmed.contains("Acc:[") {
            Some(LineClassification::Telemetry(trimmed.to_string()))
        } else {
            Some(LineClassification::CliResponse(trimmed.to_string()))
        }
    }

    #[allow(dead_code)]
    pub fn stop(&self) {
        self.running.store(false, Ordering::Relaxed);
    }
}

/// Classification of lines received from the serial link
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum LineClassification {
    Telemetry(String),
    CliResponse(String),
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn test_serial_control_variants() {
        let connect = SerialControl::Connect {
            port: "COM38".to_string(),
            baud_rate: 57600,
        };
        let disconnect = SerialControl::Disconnect;
        let rescan = SerialControl::Rescan;

        assert_eq!(
            connect,
            SerialControl::Connect {
                port: "COM38".to_string(),
                baud_rate: 57600
            }
        );
        assert_ne!(connect, disconnect);
        assert_ne!(disconnect, rescan);
    }

    #[test]
    fn test_classify_telemetry_packet() {
        let raw = "[1030Hz-IMU|51Hz-Baro|10Hz-Mag] Acc:[+0.05, -0.12, +9.81] | MS5611: 1013.25hPa, 12.3m, +0.1m/s | IST8310: [+0.15, -0.25, +0.40]G, Yaw:145.2°(SE) | SAFE: DISARMED (Ready to Arm) | SD: [OK, 3833MB] | IO: [OK, v5.2, SAFE, 0.0V, 50Hz] | BATT: 12.45V (85%, 3S, 1.2A, 450mAh) | GPS: FIX (3D, 14 Sats, 21.028511, 105.804817, 0.4m/s)\r\n";
        let classification = SerialReader::classify_line(raw);
        assert!(matches!(classification, Some(LineClassification::Telemetry(_))));
    }

    #[test]
    fn test_classify_cli_responses() {
        let lines = vec![
            "--- Pixhawk 2.4.8 CLI Commands ---",
            "help         - Show this list of available commands",
            "[SD] Capacity: 3833MB, Status: OK",
            "[IO] Status: v5.2, SAFE, 0.0V, 50Hz",
            "[PARAM] Flight parameters successfully saved to FRAM Sector 2!",
            "[MAIN TEST] Channel 1 pulse set to 1100 us",
            "System arming sequence started...",
        ];

        for line in lines {
            let classification = SerialReader::classify_line(line);
            assert_eq!(
                classification,
                Some(LineClassification::CliResponse(line.trim().to_string())),
                "Failed to classify CLI line: {}",
                line
            );
        }
    }

    #[test]
    fn test_classify_empty_lines() {
        assert_eq!(SerialReader::classify_line(""), None);
        assert_eq!(SerialReader::classify_line("   \r\n\t  "), None);
    }

    #[test]
    fn test_live_available_ports() {
        let ports = serialport::available_ports().unwrap_or_default();
        let _ = prioritize_serial_ports(ports);
    }

    #[test]
    fn test_full_reader_pipeline() {
        let (tx_state, rx_state) = crossbeam_channel::unbounded::<FlightState>();
        let (_tx_cmd, rx_cmd) = crossbeam_channel::unbounded::<String>();
        let (tx_cli, _rx_cli) = crossbeam_channel::unbounded::<String>();
        let (_tx_ctrl, rx_ctrl) = crossbeam_channel::unbounded::<SerialControl>();
        let (tx_ports, _rx_ports) = crossbeam_channel::unbounded::<Vec<String>>();

        let reader = SerialReader::new();
        reader.start(tx_state, tx_cli, rx_cmd, rx_ctrl, tx_ports);

        std::thread::sleep(std::time::Duration::from_millis(300));
        let mut _any_received = false;
        while let Ok(_) = rx_state.try_recv() {
            _any_received = true;
        }
        reader.stop();
    }
}
