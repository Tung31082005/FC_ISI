@echo off
setlocal
echo ===================================================
echo     Aero-Rust GCS for Pixhawk 2.4.8 (eframe/egui)
echo ===================================================

set PATH=C:\Users\TungNguyen\mingw64\bin;C:\Users\TungNguyen\.cargo\bin;%PATH%

cd /d "%~dp0"
echo [OK] Khoi dong Aero-Rust GCS (Auto-rebuild on change)...
cargo run --release

endlocal
