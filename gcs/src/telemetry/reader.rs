use crate::state::FlightState;
use crate::telemetry::parser::TelemetryParser;
use crossbeam_channel::Sender;
use std::io::{BufRead, BufReader};
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::Arc;
use std::thread;
use std::time::Duration;

/// Background worker thread that handles serial port detection, auto-reconnect, and line reading.
pub struct SerialReader {
    running: Arc<AtomicBool>,
}

impl SerialReader {
    pub fn new() -> Self {
        Self {
            running: Arc::new(AtomicBool::new(true)),
        }
    }

    /// Spawns background thread scanning COM ports and parsing telemetry lines.
    pub fn start(&self, tx: Sender<FlightState>, baud_rate: u32) {
        let running = self.running.clone();

        thread::spawn(move || {
            let mut state = FlightState::default();
            state.baud_rate = baud_rate;

            while running.load(Ordering::Relaxed) {
                // Find potential Pixhawk COM port
                let ports = serialport::available_ports().unwrap_or_default();
                let mut target_port: Option<String> = None;

                for p in &ports {
                    // Pixhawk USB CDC usually shows as COMx or has USB VID/PID
                    target_port = Some(p.port_name.clone());
                    break;
                }

                if let Some(port_name) = target_port {
                    log::info!("Attempting connection to {} @ {} baud", port_name, baud_rate);
                    state.port_name = port_name.clone();

                    if let Ok(port) = serialport::new(&port_name, baud_rate)
                        .timeout(Duration::from_millis(500))
                        .open()
                    {
                        log::info!("Successfully connected to {}", port_name);
                        state.connected = true;
                        let _ = tx.send(state.clone());

                        let mut reader = BufReader::new(port);
                        let mut line_buf = String::with_capacity(512);

                        while running.load(Ordering::Relaxed) {
                            line_buf.clear();
                            match reader.read_line(&mut line_buf) {
                                Ok(0) => {
                                    // End of stream / device disconnected
                                    log::warn!("Serial port EOF, reconnecting...");
                                    break;
                                }
                                Ok(_) => {
                                    if TelemetryParser::parse_line(&line_buf, &mut state) {
                                        let _ = tx.send(state.clone());
                                    }
                                }
                                Err(ref e) if e.kind() == std::io::ErrorKind::TimedOut => {
                                    // Normal timeout, loop continues
                                    continue;
                                }
                                Err(e) => {
                                    log::error!("Serial read error: {}", e);
                                    break;
                                }
                            }
                        }
                    }
                }

                state.connected = false;
                let _ = tx.send(state.clone());
                thread::sleep(Duration::from_millis(1000));
            }
        });
    }

    pub fn stop(&self) {
        self.running.store(false, Ordering::Relaxed);
    }
}
