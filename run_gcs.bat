@echo off
rem ========================================================
rem  Aero-Rust Ground Control Station for Pixhawk 2.4.8
rem ========================================================

set PATH=C:\Users\TungNguyen\mingw64\bin;C:\Users\TungNguyen\.cargo\bin;%PATH%

if exist "%~dp0gcs\target\release\aero-rust-gcs.exe" (
    echo [OK] Dang khoi dong Aero-Rust GCS (Release 60FPS)...
    start "" "%~dp0gcs\target\release\aero-rust-gcs.exe"
) else (
    echo Dang bien dich va khoi dong GCS...
    call "%~dp0gcs\run_gcs.bat"
)
