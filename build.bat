@echo off
rem ========================================================
rem  Bien dich ChibiOS RTOS cho Pixhawk 2.4.8 (STM32F427)
rem ========================================================

set "PATH=C:\Program Files\Git\usr\bin;C:\Users\TungNguyen\px4-toolchain\bin;%PATH%"

cd /d "%~dp0firmware"

echo [1/2] Dang bien dich firmware bang GNU ARM Toolchain (GCC 9.3)...
make -j4
if %ERRORLEVEL% neq 0 (
    echo.
    echo [LOI] Bien dich that bai! Vui long kiem tra code.
    exit /b %ERRORLEVEL%
)

echo.
echo [2/2] Dang dong goi file binary sang dinh dang chuan .px4 (Board ID: 9)...
python "%~dp0tools\make_px4.py" "%~dp0firmware\build\Pixhawk_ChibiOS.bin" "%~dp0firmware\build\Pixhawk_ChibiOS.px4"

echo.
echo ========================================================
echo  BIEN DICH THANH CONG!
echo  File san pham: firmware\build\Pixhawk_ChibiOS.px4
echo  Chay 'upload.bat' de nap vao Pixhawk qua bootloader.
echo ========================================================
