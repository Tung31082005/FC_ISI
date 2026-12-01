#!/usr/bin/env bash
# ========================================================
#  Build ChibiOS firmware for Pixhawk 2.4.8 on Linux / Jetson
#  (Linux equivalent of build.bat)  ->  firmware/build/Pixhawk_ChibiOS.px4
# ========================================================
#  ./build.sh          normal build (always make clean first)
#  ./build.sh trace    LED boot-stage diagnostic build (docs/PIXHAWK_BOOT_DEBUG.md)
#  ARM_TOOLCHAIN=/opt/gcc-arm-9/bin ./build.sh   pick a specific toolchain
set -euo pipefail
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
JOBS="${JOBS:-$(nproc 2>/dev/null || echo 2)}"
[ -n "${ARM_TOOLCHAIN:-}" ] && export PATH="$ARM_TOOLCHAIN:$PATH"
EXTRA=""
if [ "${1:-}" = "trace" ]; then
  EXTRA="BOOT_TRACE=1"
  echo "[INFO] BOOT_TRACE: LED PE12 blinks per boot stage, IWDG disabled."
fi

if ! command -v arm-none-eabi-gcc >/dev/null 2>&1; then
  echo "[LOI] Khong tim thay arm-none-eabi-gcc."
  echo "      Ubuntu / Jetson:  sudo apt install gcc-arm-none-eabi libnewlib-arm-none-eabi make python3"
  exit 1
fi
GCCVER="$(arm-none-eabi-gcc -dumpversion)"
echo "[INFO] Toolchain: GCC $GCCVER ($(command -v arm-none-eabi-gcc))"
if [ "${GCCVER%%.*}" -ge 11 ]; then
  echo "[CANH BAO] GCC $GCCVER chua duoc kiem chung tren Pixhawk voi ChibiOS 21.11 cua du an"
  echo "           (firmware da bay thu duoc build bang GCC 9.3.1). Neu ket bootloader: dung GCC 9.3 / 10.3."
fi

if [ ! -f "$ROOT/chibios/os/rt/include/ch.h" ]; then
  echo "[LOI] Thieu ma nguon ChibiOS trong $ROOT/chibios (clone repo day du, khong dung --depth tren submodule)."
  exit 1
fi

echo "[0/2] make clean..."
make -C "$ROOT/firmware" clean >/dev/null
echo "[1/2] Bien dich firmware (make -j$JOBS $EXTRA)..."
make -C "$ROOT/firmware" -j"$JOBS" $EXTRA

echo "[2/2] Dong goi .bin -> .px4 (Board ID 9)..."
python3 "$ROOT/tools/make_px4.py" "$ROOT/firmware/build/Pixhawk_ChibiOS.bin" \
        "$ROOT/firmware/build/Pixhawk_ChibiOS.px4"

echo "========================================================"
echo " BIEN DICH THANH CONG: firmware/build/Pixhawk_ChibiOS.px4"
echo " Nap: ./upload.sh"
echo "========================================================"
