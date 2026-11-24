mod actuator;
mod filter;
mod param;
mod state;
mod telemetry;
mod ui;

use crossbeam_channel::unbounded;
use eframe::egui;
use state::FlightState;
use telemetry::{SerialControl, SerialReader};
use ui::GcsApp;

fn main() -> eframe::Result<()> {
    env_logger::Builder::from_env(env_logger::Env::default().default_filter_or("info")).init();
    log::info!("Starting Aero-Rust GCS for Pixhawk 2.4.8...");

    // Channel for decoupled telemetry communication (Thread-safe, non-blocking UI)
    let (tx_state, rx_state) = unbounded::<FlightState>();

    // Bidirectional serial command dispatch channel
    let (tx_cmd, rx_cmd) = unbounded::<String>();

    // Bidirectional CLI text response channel (Pixhawk CLI -> GCS Terminal)
    let (tx_cli, rx_cli) = unbounded::<String>();

    // Dynamic serial connection control channel
    let (tx_ctrl, rx_ctrl) = unbounded::<SerialControl>();

    // Available COM ports broadcast channel
    let (tx_ports, rx_ports) = unbounded::<Vec<String>>();

    // Start background serial reader with dynamic COM port management and bidirectional CLI streaming
    let reader = SerialReader::new();
    reader.start(tx_state, tx_cli, rx_cmd, rx_ctrl, tx_ports);

    // Native window viewport configuration
    let native_options = eframe::NativeOptions {
        viewport: egui::ViewportBuilder::default()
            .with_title("Aero-Rust GCS — Pixhawk 2.4.8")
            .with_inner_size([1280.0, 720.0])
            .with_min_inner_size([960.0, 540.0]),
        ..Default::default()
    };

    eframe::run_native(
        "aero_rust_gcs",
        native_options,
        Box::new(|_cc| {
            Ok(Box::new(GcsApp::new(
                rx_state, tx_cmd, rx_cli, tx_ctrl, rx_ports,
            )))
        }),
    )
}
