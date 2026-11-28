@echo off
rem ========================================================
rem  Bien dich va nap Firmware cho ESP32S Telemetry Bridge
rem ========================================================

cd /d "%~dp0esp32_bridge"

python -m platformio --version >nul 2>nul
if %ERRORLEVEL% neq 0 (
    echo [INFO] Khong tim thay PlatformIO. Dang cai dat qua pip...
    python -m pip install -U platformio
    if %ERRORLEVEL% neq 0 (
        echo [LOI] Khong the cai dat PlatformIO. Vui long kiem tra Python/pip.
        exit /b 1
    )
)

echo [1/1] Dang bien dich va nap code cho ESP32S (UART2: RX=16, TX=17, 57600 baud)...
python -m platformio run -t upload
if %ERRORLEVEL% neq 0 (
    echo.
    echo [LOI] Nap ESP32S that bai! Hay kiem tra cap USB va giu nut BOOT neu can.
    exit /b %ERRORLEVEL%
)

echo.
echo ========================================================
echo  NAP ESP32S THANH CONG!
echo  - WiFi AP   : FC_ISI_Telem (Mat khau: fcisitelem)
echo  - Web UI    : http://192.168.4.1 (Xem goc & Chinh PID)
echo  - QGC UDP   : Port 14550
echo  - Bluetooth : FC_ISI_BT
echo ========================================================
