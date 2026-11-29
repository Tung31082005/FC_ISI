@echo off
echo ============================================================
echo  Build, Upload and Monitor ESP32 Stage-1 MAVLink Diagnostic
echo ============================================================
cd /d "%~dp0esp32_diag"
python -m platformio run -t upload -t monitor
