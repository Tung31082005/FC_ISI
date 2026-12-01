#!/usr/bin/env bash
# Pixhawk 2.4.8 <-> Linux/Jetson USB diagnosis. Run, then unplug/replug the Pixhawk when asked.
echo "=== 1. USB devices (Pixhawk IDs) ==="
lsusb | grep -iE "0483:5740|26ac|1209:5740|2dae|3d robotics|stm" || echo "(khong thay Pixhawk trong lsusb)"
echo
echo "=== 2. Serial nodes ==="
ls -l /dev/ttyACM* /dev/serial/by-id/ 2>/dev/null || echo "(khong co /dev/ttyACM* / by-id)"
ls -l /dev/pixhawk_imu 2>/dev/null || echo "(chua co /dev/pixhawk_imu: can firmware FC_ISI 0483:5740 + udev rule)"
echo
echo "=== 3. Permissions / services ==="
id -nG | grep -qw dialout && echo "dialout: OK" || echo "dialout: THIEU  -> sudo usermod -aG dialout $USER (dang xuat/nhap lai)"
systemctl is-active ModemManager 2>/dev/null | sed 's/^/ModemManager: /'
[ -f /etc/udev/rules.d/99-pixhawk-imu.rules ] && echo "udev rule: OK" || echo "udev rule: THIEU -> sudo cp companion/jetson/udev/99-pixhawk-imu.rules /etc/udev/rules.d/ && sudo udevadm control --reload-rules && sudo udevadm trigger"
echo
echo "=== 4. Kernel log: RUT cap Pixhawk, CAM LAI trong 15 s ==="
timeout 15 dmesg -w 2>/dev/null | grep -iE "usb|acm|cdc" || sudo timeout 15 dmesg -w | grep -iE "usb|acm|cdc"
echo
cat <<'TXT'
=== Cach doc ===
 * Khong co dong "New USB device" khi cam  -> cap chi sac (khong co loi du lieu) / cong USB hong
 * idVendor=26ac idProduct=0011 roi bien mat sau ~1-5 s
                                          -> bootloader PX4 OK; firmware ung dung chua nap hoac khong chay
 * idVendor=0483 idProduct=5740 + ttyACM  -> firmware FC_ISI dang chay (dung duoc /dev/pixhawk_imu)
 * idVendor=26ac idProduct=0011 roi 26ac:0011/0010 hoac 1209:5740 -> dang chay PX4/ArduPilot, chua nap FC_ISI
TXT
