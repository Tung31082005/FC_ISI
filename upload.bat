@echo off
rem ========================================================
rem  Nap Firmware ChibiOS vao Pixhawk 2.4.8 (Board ID: 9)
rem ========================================================

set FW_FILE="%~dp0firmware\build\Pixhawk_ChibiOS.px4"

if not exist %FW_FILE% (
    echo [LOI] Khong tim thay file %FW_FILE%!
    echo Vui long chay 'build.bat' truoc khi nap.
    exit /b 1
)

echo Dang tim kiem Pixhawk va cho ket noi Bootloader...
echo (Neu chua cam, hay cam cap USB vao Pixhawk bay gio)
echo.

python "%~dp0tools\px4_uploader.py" %* %FW_FILE%
