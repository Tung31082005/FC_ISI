@echo off
setlocal EnableDelayedExpansion
rem ========================================================
rem  Bien dich ChibiOS RTOS cho Pixhawk 2.4.8 (STM32F427)
rem
rem  build.bat           : build binh thuong (luon make clean truoc)
rem  build.bat trace     : build chan doan LED BOOT_TRACE (xem docs/PIXHAWK_BOOT_DEBUG.md)
rem  set ARM_TOOLCHAIN=C:\duong\dan\toi\gcc-arm\bin  : chon toolchain cu the (khuyen nghi GCC 9.3 / 10.3)
rem ========================================================

if defined ARM_TOOLCHAIN set "PATH=%ARM_TOOLCHAIN%;%PATH%"
set "PATH=C:\Program Files\Git\usr\bin;C:\Users\TungNguyen\px4-toolchain\bin;%PATH%"

where arm-none-eabi-gcc >nul 2>nul
if %ERRORLEVEL% neq 0 (
    echo [LOI] Khong tim thay arm-none-eabi-gcc. Dat ARM_TOOLCHAIN=...\bin
    exit /b 1
)
for /f "delims=" %%v in ('arm-none-eabi-gcc -dumpversion') do set "GCCVER=%%v"
for /f "tokens=1 delims=." %%m in ("!GCCVER!") do set "GCCMAJOR=%%m"
for /f "delims=" %%p in ('where arm-none-eabi-gcc') do if not defined GCCPATH set "GCCPATH=%%p"
echo [INFO] Toolchain: GCC !GCCVER!  (!GCCPATH!)
if !GCCMAJOR! GEQ 11 (
    echo [CANH BAO] GCC !GCCVER! chua duoc kiem chung tren Pixhawk voi ChibiOS 21.11 cua du an.
    echo            Firmware da bay thu duoc build bang GCC 9.3.1 ^(9-2020-q2-update^).
    echo            Neu Pixhawk ket o bootloader sau khi nap: dung GCC 9.3 / 10.3-2021.10.
)

set "EXTRA="
if /i "%~1"=="trace" (
    set "EXTRA=BOOT_TRACE=1"
    echo [INFO] Che do chan doan BOOT_TRACE: LED PE12 nhay theo tung buoc khoi dong, IWDG tat.
)

cd /d "%~dp0firmware"

echo [0/2] Don dep ban build cu (make clean)...
make clean >nul

echo [1/2] Dang bien dich firmware (GCC !GCCVER!)...
make -j4 !EXTRA!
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
echo  BIEN DICH THANH CONG! (GCC !GCCVER! !EXTRA!)
echo  File san pham: firmware\build\Pixhawk_ChibiOS.px4
echo  Chay 'upload.bat' de nap vao Pixhawk qua bootloader.
echo ========================================================
