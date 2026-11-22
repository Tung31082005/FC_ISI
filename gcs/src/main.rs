mod state;
mod telemetry;
mod ui;

use crossbeam_channel::unbounded;
use eframe::egui;
use state::FlightState;
use telemetry::SerialReader;
use ui::GcsApp;

fn main() -> eframe::Result<()> {
    env_logger::Builder::from_env(env_logger::Env::default().default_filter_or("info")).init();
    log::info!("Starting Aero-Rust GCS for Pixhawk 2.4.8...");

    // Channel for decoupled telemetry communication (Thread-safe, non-blocking UI)
    let (tx, rx) = unbounded::<FlightState>();

    // Start background serial reader on TELEM/USB default baud 57600
    let reader = SerialReader::new();
    reader.start(tx, 57600);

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
        Box::new(|_cc| Ok(Box::new(GcsApp::new(rx)))),
    )
}
