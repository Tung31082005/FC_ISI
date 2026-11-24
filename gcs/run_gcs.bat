@echo off
setlocal
echo ===================================================
echo     Aero-Rust GCS for Pixhawk 2.4.8 (eframe/egui)
echo ===================================================

set PATH=C:\Users\TungNguyen\mingw64\bin;C:\Users\TungNguyen\.cargo\bin;%PATH%

if exist "%~dp0target\release\aero-rust-gcs.exe" (
    echo Launching Release Build...
    start "" "%~dp0target\release\aero-rust-gcs.exe"
) else if exist "%~dp0target\debug\aero-rust-gcs.exe" (
    echo Launching Debug Build...
    start "" "%~dp0target\debug\aero-rust-gcs.exe"
) else (
    echo Building and launching GCS...
    cd /d "%~dp0"
    cargo run --release
)

endlocal
