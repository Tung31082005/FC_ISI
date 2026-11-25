@echo off
setlocal
rem ========================================================
rem  Aero-Rust Ground Control Station for Pixhawk 2.4.8
rem ========================================================

set PATH=C:\Users\TungNguyen\mingw64\bin;C:\Users\TungNguyen\.cargo\bin;%PATH%

cd /d "%~dp0gcs"
echo [OK] Khoi dong Aero-Rust GCS (Auto-rebuild on change)...
cargo run --release

endlocal
