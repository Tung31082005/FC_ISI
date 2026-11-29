@echo off
echo ============================================================
echo  Build and Upload ESP32 WiFi AP + MAVLink UDP + Web Config
echo ============================================================
cd /d "%~dp0esp32_mavlink_wifi"
python -m platformio run -t upload
