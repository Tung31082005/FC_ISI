#!/usr/bin/env bash
# ========================================================
#  Build ChibiOS firmware for Pixhawk 2.4.8 on Linux / Jetson
#  (Linux equivalent of build.bat)  ->  firmware/build/Pixhawk_ChibiOS.px4
# ========================================================
set -euo pipefail
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
JOBS="${JOBS:-$(nproc 2>/dev/null || echo 2)}"

if ! command -v arm-none-eabi-gcc >/dev/null 2>&1; then
  echo "[LOI] Khong tim thay arm-none-eabi-gcc."
  echo "      Ubuntu / Jetson:  sudo apt install gcc-arm-none-eabi libnewlib-arm-none-eabi make python3"
  exit 1
fi
echo "[INFO] Toolchain: $(arm-none-eabi-gcc --version | head -1)"

if [ ! -f "$ROOT/chibios/os/rt/include/ch.h" ]; then
  echo "[LOI] Thieu ma nguon ChibiOS trong $ROOT/chibios (clone repo day du, khong dung --depth tren submodule)."
  exit 1
fi

echo "[1/2] Bien dich firmware (make -j$JOBS)..."
make -C "$ROOT/firmware" -j"$JOBS"

echo "[2/2] Dong goi .bin -> .px4 (Board ID 9)..."
python3 "$ROOT/tools/make_px4.py" "$ROOT/firmware/build/Pixhawk_ChibiOS.bin" \
        "$ROOT/firmware/build/Pixhawk_ChibiOS.px4"

echo "========================================================"
echo " BIEN DICH THANH CONG: firmware/build/Pixhawk_ChibiOS.px4"
echo " Nap: ./upload.sh"
echo "========================================================"
