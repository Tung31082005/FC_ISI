#!/usr/bin/env bash
# ========================================================
#  Flash Pixhawk 2.4.8 (Board ID 9) from Linux / Jetson over micro-USB
#  (Linux equivalent of upload.bat)
#
#  Usage: ./upload.sh            # auto-detect
#         ./upload.sh --port /dev/ttyACM0
# ========================================================
set -euo pipefail
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
FW="$ROOT/firmware/build/Pixhawk_ChibiOS.px4"

if [ ! -f "$FW" ]; then
  echo "[LOI] Khong tim thay $FW. Chay ./build.sh truoc."
  exit 1
fi
python3 -c "import serial" 2>/dev/null || { echo "[LOI] Thieu pyserial: sudo apt install python3-serial"; exit 1; }

# Serial ports need the dialout group (log out / in after adding)
if ! id -nG | grep -qw dialout && [ "$(id -u)" != "0" ]; then
  echo "[CANH BAO] User '$USER' chua thuoc nhom dialout -> khong mo duoc /dev/ttyACM*."
  echo "           sudo usermod -aG dialout $USER   (roi dang xuat / dang nhap lai), hoac chay voi sudo."
fi
# ModemManager probes new /dev/ttyACM* and breaks the bootloader handshake
if systemctl is-active --quiet ModemManager 2>/dev/null; then
  echo "[CANH BAO] ModemManager dang chay va co the chen vao bootloader: sudo systemctl disable --now ModemManager"
fi

# If the FC_ISI firmware (0483:5740) is running, ask it to reboot into the bootloader
# (the PX4 uploader only knows how to reboot PX4/ArduPilot over MAVLink).
python3 - <<'EOF' || true
import time
try:
    from serial.tools import list_ports
    import serial
except ImportError:
    raise SystemExit
for p in list_ports.comports():
    if (p.vid, p.pid) == (0x0483, 0x5740):
        print(f"[INFO] FC_ISI firmware tren {p.device}: gui 'reboot' de vao bootloader...")
        try:
            with serial.Serial(p.device, 115200, timeout=0.5) as s:
                s.write(b"imu_stream 0\r\n")
                time.sleep(0.1)
                s.write(b"reboot\r\n")
                time.sleep(0.3)
        except Exception as e:
            print(f"[INFO] Khong gui duoc lenh reboot ({e}); hay rut/cam lai cap USB khi duoc nhac.")
EOF

echo "Dang cho bootloader Pixhawk (26AC:0011)..."
echo "Neu Pixhawk dang chay firmware khac (PX4/ArduPilot) uploader se tu reboot qua MAVLink;"
echo "neu khong thay gi: RUT cap USB roi CAM LAI trong luc dang cho."
echo
exec python3 "$ROOT/tools/px4_uploader.py" "$@" "$FW"
