# ISILAB VIO (MSCKF) – IMU: Xsens MTi-3 cắm thẳng USB vào Jetson (mặc định) hoặc Pixhawk 2.4.8

Thuật toán VIO lấy từ repo **`23020889-netizen/VIO`**, nhánh `jetson-nano-optimization`, commit `1bff578`:
- MSCKF + KLT, camera RGB-D Asus Xtion Pro, tối ưu cho Jetson Nano.
- README gốc giữ nguyên ở [README_ORIGINAL.md](README_ORIGINAL.md).

Thư mục này **giữ nguyên thuật toán** (`msckf.py`, `feature_tracker.py`, `xtion_rgbd.py`…) và chỉ thêm:

| File | Thay đổi |
|---|---|
| `vio_system/xsens_usb_stream.py` (mới) | `XsensUsbStream`: đọc **Xsens MTi-3 trực tiếp qua USB** (Xbus, package `../xsens_imu`), không qua ESP32; hệ trục giống firmware ESP32 cũ |
| `vio_system/pixhawk_imu_stream.py` (mới) | `PixhawkImuStream`: cùng giao diện với `ImuStream` (`start/stop/get_latest/get_between`, `ImuSample(timestamp, accel, gyro, rpy_deg, tag)`), lấy dữ liệu từ Pixhawk qua micro-USB |
| `vio_system/pc_link.py` (mới) | Gửi kết quả VIO về PC qua Ethernet (UDP): x, y, z + quaternion, bản đồ voxel, bản đồ điểm đặc trưng, ảnh KLT |
| `vio_system/main_vio.py` | `--imu-source xsens_usb` (mặc định) / `pixhawk`, `--xsens-keep-config`, `--imu-rate`, `--pc-host`, `--pc-port`; sigma yaw 10° cho phép đo tư thế của Pixhawk |
| `vio_system/msckf.py` | `end_frame()`: chống trôi khi mất thị giác; `max_speed` / `vision_timeout` cấu hình được; `frame_diag` chẩn đoán từng khung |
| `tools/analyze_vio_log.py` (mới) | Tóm tắt `vio_log.csv`: FPS, trễ IMU, tỉ lệ cập nhật camera, các lần mất thị giác kèm nguyên nhân |
| `tests/test_drift_guard.py` (mới) | Tái hiện log thử nghiệm (trôi 25 m) và kiểm tra cơ chế chống trôi (còn 0.02 m) |
| `tests/test_xsens_usb.py` (mới) | 30 test: Xbus, hệ trục giống ESP32, MTi-3 giả → `XsensUsbStream` → MSCKF thật |
| `tests/test_pixhawk_integration.py` (mới) | 24 test: quy ước hệ trục/tư thế so với mô hình trọng lực MSCKF; Pixhawk giả → `PixhawkImuStream` → **MSCKF thật** đứng yên không trôi; `PcLink` → viewer PC |

Không đưa vào (dung lượng lớn, lấy ở repo gốc nếu cần):
- `models/` (64 MB): chỉ cần cho chế độ webcam + AI depth và detector XFeat.
- `tools/openni2/`: driver Windows.
- Các file `.docx` / `.pdf`.

## Chạy trên Jetson
```bash
pip3 install -r requirements.txt
```
Xsens MTi-3 cắm USB vào Jetson (mặc định):
```bash
sudo cp ../udev/99-xsens-imu.rules /etc/udev/rules.d/ && sudo udevadm control --reload-rules && sudo udevadm trigger
```
Xsens đặt phẳng, mũi tên X cùng hướng camera nhìn:
```bash
python3 run_vio.py --mode xtion --port /dev/xsens_imu --xsens-axes native --cam-imu-preset forward_flu \
    --pc-host 192.168.10.1 --jetson --headless
```
- Lúc khởi động, dòng `Xsens dung yen: ... truc huong LEN` cho biết hệ trục. Nếu có dòng `[CHU Y]` thì làm theo gợi ý trong đó.
- **Giữ vật trong ảnh cách camera ≥ 0.6 m.** Xtion không đo được độ sâu dưới khoảng 0.5 m, khi đó camera không sửa được vị trí.
- **Chống trôi:** quá `--vision-timeout` (1 s) không có cập nhật camera nào thì vận tốc bị chặn về 0 và dừng ghi bản đồ. Vận tốc tối đa `--max-speed` (2 m/s).
- **Log từng khung:** ghi vào `vio_log.csv` (`--log-csv`). Phân tích bằng:
  ```bash
  python3 tools/analyze_vio_log.py vio_log.csv --plot vio_log.png
  ```
Pixhawk làm IMU:
```bash
python3 run_vio.py --imu-source pixhawk --mode xtion --port /dev/pixhawk_imu --imu-rate 100 \
    --cam-imu-preset forward_flu --pc-host 192.168.10.1 --jetson --headless
```

Trên PC:
```bash
python3 ../../pc/vio_viewer.py
```
Web dashboard cũ vẫn chạy ở `http://<jetson>:8080`.

Quay lại Xsens/ESP32-C6 như trước:
```bash
python3 run_vio.py --imu-source xsens --port /dev/ttyACM0
```

Test:
```bash
python3 -m pytest -q tests
```
Kết quả: 80 passed, 3 skipped (17 test gốc + 63 test mới).

Hướng dẫn đầy đủ: [docs/JETSON_PIXHAWK_IMU_VIO.md](../../../docs/JETSON_PIXHAWK_IMU_VIO.md)
