# IMU Pixhawk 2.4.8 thay Xsens cho VIO trên Jetson, và gửi VIO về PC qua Ethernet

Nhánh `feat/vio` (từ `feat/jetson_imu_usb`, nền `base_dev` @ `be19803`). Thuật toán VIO: **ISILAB MSCKF** từ `23020889-netizen/VIO` (nhánh `jetson-nano-optimization` @ `1bff578`), đặt tại `companion/jetson/vio/`.

> ⚠️ **Trạng thái:**
> - Đã kiểm thử bằng build firmware, **13 test** phía `companion/tests` (chạy cả code C thật của firmware trên máy host) và **41 test** phía `companion/jetson/vio/tests` (17 test gốc của VIO + 24 test tích hợp, trong đó có test chạy **MSCKF thật** với dữ liệu Pixhawk giả lập), cùng chạy thử viewer với dữ liệu giả lập.
> - **Chưa thử trên Pixhawk + Jetson + Xtion thật.**

---

## 1. Kiến trúc

```
┌──────────────── Pixhawk 2.4.8 (FC_ISI firmware) ────────────────┐
│ MPU-6000 @1 kHz ─DRDY/EXTI─► FastSensorThread (HIGHPRIO)          │
│   (calib, hệ thân FRD) ──► imu_stream_push()  ← lock-free ~0.3 µs │
│                            trung bình N mẫu (chống aliasing)       │
│                            ring 128 ─► ImuStreamThread ─► USB CDC  │
└────────────────────────────────────────────────┬─────────────────┘
                                micro-USB ↔ USB-A │ gói nhị phân 58 B, CRC16 
┌──────────────────────────── Jetson ────────────▼─────────────────┐
│ pixhawk_imu (Python): parser CRC + tự đồng bộ lại                 │
│   + đồng bộ đồng hồ Pixhawk→Jetson + đổi FRD→FLU (giống Xsens)    │
│   ├─► ISILAB VIO (không ROS): PixhawkImuStream ─► MSCKF + Xtion   │
│   │      └─► PcLink ─► UDP  (mục 9)                              │
│   └─► ROS 2: /imu/data (sensor_msgs/Imu), y hệt driver Xsens      │
│        VIO ROS (VINS/OpenVINS) ─► vio_link.ros2_bridge ─► UDP     │
└────────────────────────────────────────────────┬─────────────────┘
                                         Ethernet │ UDP :14660
┌──────────────────────────── PC ────────────────▼─────────────────┐
│ vio_viewer.py: x, y, z, yaw │ quỹ đạo 3D │ bản đồ điểm đặc trưng  │
│                ảnh điểm đặc trưng │ ghi CSV                       │
└───────────────────────────────────────────────────────────────────┘
```

| Thư mục / file | Nội dung |
|---|---|
| `firmware/src/comms/imu_stream.c/.h` | Module firmware: gom, trung bình và gửi IMU qua micro-USB |
| `firmware/src/drivers/mpu6000.c` | 1 lời gọi `imu_stream_push()` trong luồng 1 kHz |
| `firmware/src/comms/cli.c` | Lệnh `imu_stream <hz>` |
| `firmware/src/main.c` | Khởi động module; tắt telemetry ASCII khi đang stream |
| `companion/jetson/pixhawk_imu/` | Driver Jetson: protocol, đồng bộ thời gian, hệ trục, driver, node ROS 2, công cụ kiểm tra |
| `companion/jetson/vio_link/` | Giao thức UDP, bộ gửi, cầu ROS 2 cho VIO → PC |
| `companion/jetson/udev/99-pixhawk-imu.rules` | Đặt tên cố định `/dev/pixhawk_imu` |
| `companion/jetson/launch/pixhawk_imu_vio.launch.py` | Chạy cả 2 node bằng một lệnh |
| `companion/pc/vio_viewer.py` | Chương trình xem trên PC |
| `companion/tests/` | 13 bài test tự động |
| `companion/jetson/vio/` | **Thuật toán ISILAB VIO (MSCKF)** + `PixhawkImuStream` (thay ESP32-C6/Xsens) + `PcLink` (Ethernet) |

---

## 2. Phần cứng & đấu nối

| Kết nối | Cách nối | Ghi chú |
|---|---|---|
| Pixhawk ↔ Jetson | Cáp **micro-USB (Pixhawk) ↔ USB-A (Jetson)** | Dùng cáp ngắn, có lõi dữ liệu (không dùng cáp chỉ sạc) |
| Jetson ↔ PC | Cáp **Ethernet RJ45** (nối thẳng hoặc qua switch) | IP tĩnh, xem mục 6.1 |
| Nguồn Pixhawk | Power module (pin) **và/hoặc** 5V từ USB | Khi bay phải có power module; chỉ cấp qua USB thì động cơ không chạy |

- **Bootloader:** khi cấp nguồn, Pixhawk chạy PX4 bootloader khoảng 1–5 s (USB ID `26AC:0011`), sau đó mới chạy firmware (USB ID `0483:5740`). Driver Jetson chỉ nhận `0483:5740` và tự chờ.
- **Gắn IMU:** gắn Pixhawk lên đệm chống rung. Rung từ motor ảnh hưởng VIO nặng hơn Xsens vì MPU-6000 nhiễu hơn.
- **Gắn cứng với camera:** Pixhawk phải gắn **cứng** với camera. Đổi vị trí IMU thì **bắt buộc hiệu chuẩn lại extrinsic camera–IMU** (mục 5.4).

---

## 3. Firmware Pixhawk

### 3.1. Đã thêm gì
- **Lấy mẫu:** trong `FastSensorThread` (1 kHz, có ngắt DRDY và timestamp phần cứng DWT 1 µs), mỗi mẫu đã calib (bias/scale gia tốc, bias gyro) và đã xoay về **hệ thân FRD** được đưa vào `imu_stream_push()`. Đây đúng là dữ liệu mà Mahony AHRS và bộ điều khiển bay đang dùng, tức là hệ trục đã được kiểm chứng khi bay.
- **Giảm tần số có chống aliasing:** từ 1 kHz xuống tần số yêu cầu bằng **trung bình hộp** (box-car) N mẫu, không bỏ mẫu. Timestamp đặt ở **giữa cửa sổ** trung bình.
- **Timestamp 64-bit:** mở rộng bộ đếm 32 bit µs (tràn sau khoảng 71 phút) lên 64 bit, nên không bao giờ nhảy lùi.
- **Không chặn luồng bay:** producer lock-free khoảng 0.3 µs/mẫu; ring buffer 128 mẫu. Một luồng riêng (`NORMALPRIO+1`, chu kỳ 2 ms) đóng gói theo lô và ghi USB với timeout 5 ms. Jetson không đọc kịp thì luồng bay **không bao giờ** bị ảnh hưởng (mẫu bị đếm vào `ring_overflow`).
- **Bật / tắt:** lệnh CLI `imu_stream <hz>` với `hz ∈ {0, 100, 200, 250, 500, 1000}`.
  - Jetson phải lặp lại lệnh **mỗi ≤ 5 s** (driver gửi mỗi 1 s). Nếu không, firmware **tự tắt stream** và cổng USB quay lại hoạt động bình thường cho app GCS (telemetry ASCII + CLI).
- **Khi đang stream:** telemetry ASCII 50 Hz trên USB bị tắt để không chen vào luồng nhị phân. CLI vẫn nhận lệnh.

### 3.2. Định dạng gói (little-endian)
```
A5 5A | type | len | payload[len] | CRC16-CCITT (init 0xFFFF, poly 0x1021) trên type..payload
type 0x01 IMU6   (len 52, tổng 58 B, protocol v2):
   u16 seq | u8 flags | u8 n_avg | u64 t_us | f32 ax ay az [m/s²] | f32 gx gy gz [rad/s] | f32 temp [°C]
   | f32 roll pitch yaw [rad]  (tư thế Mahony AHRS, FRD so với NED, lấy ở mẫu giữa cửa sổ; NaN nếu chưa hội tụ)
   flags: bit0 IMU khỏe, bit1 gyro đã calib, bit2 gần bão hòa (|a| > 15 g), bit3 tư thế hợp lệ
   (gói len 40 của protocol v1 vẫn đọc được, khi đó không có tư thế)
type 0x02 STATUS (len 16, 1 Hz):
   u32 produced | u32 ring_overflow | u32 usb_short_writes | u16 rate_hz | u16 proto=1
```
- Các khoảng trống trong `seq` cho biết số mẫu bị mất.
- Băng thông ở 1000 Hz là 58 kB/s, rất nhỏ so với USB Full-Speed.

### 3.3. Build & nạp

**Windows:**
```bat
build.bat
upload.bat
```

**Linux / Jetson** (thêm từ commit này, trước đây repo chỉ có script `.bat`):
```bash
sudo apt install gcc-arm-none-eabi libnewlib-arm-none-eabi make python3-serial
```
```bash
sudo usermod -aG dialout $USER
```
(sau lệnh trên phải đăng xuất rồi đăng nhập lại)
```bash
sudo systemctl disable --now ModemManager
```
```bash
./build.sh
```
```bash
./upload.sh
```
- `upload.sh` kiểm tra quyền `dialout` và ModemManager trước khi nạp.
- Nếu Pixhawk đang chạy firmware FC_ISI, script tự gửi lệnh `reboot` để vào bootloader. Nếu đang chạy PX4/ArduPilot thì uploader tự reboot qua MAVLink.
- Không tự vào bootloader được thì **rút rồi cắm lại cáp micro-USB** trong lúc script đang chờ (`Waiting for bootloader...`).

**Kiểm tra sau khi nạp:**
- `lsusb | grep 0483` phải ra `0483:5740 STMicroelectronics Virtual COM Port`.
- Nếu **không ra**: chạy `tools/pixhawk_usb_check.sh`, rút/cắm cáp khi được nhắc, rồi đọc phần hướng dẫn in ra ở cuối:
  - Không thấy thiết bị USB nào: cáp chỉ sạc (không có lõi dữ liệu) hoặc cổng hỏng.
  - Chỉ thấy `26ac:0011` vài giây rồi mất: bootloader chạy nhưng firmware chưa được nạp.
  - Thấy `26ac:0011` rồi PX4/ArduPilot: Pixhawk vẫn chạy firmware cũ, chưa nạp FC_ISI.
- Toolchain trên JetPack 4 (Ubuntu 18.04) là GCC 6, đã cũ. Nếu `./build.sh` lỗi thì build trên PC (Windows `build.bat` hoặc Ubuntu x86) rồi chép `firmware/build/Pixhawk_ChibiOS.px4` sang Jetson và chỉ chạy `./upload.sh`.
- Bản build tham khảo: 180,624 byte.
- Kiểm tra nhanh bằng terminal USB (hoặc tab CLI của app GCS): gõ `imu_stream` không kèm số để xem trạng thái. Gõ `imu_stream 200` thì terminal sẽ hiện ký tự rác, đó là luồng nhị phân. Sau 5 s không gửi lại lệnh, telemetry ASCII tự chạy lại.

---

## 4. Jetson: đọc IMU

### 4.1. Cài đặt (một lần)
```bash
sudo apt install python3-serial
```
```bash
sudo cp companion/jetson/udev/99-pixhawk-imu.rules /etc/udev/rules.d/
```
```bash
sudo udevadm control --reload-rules && sudo udevadm trigger
```
```bash
echo 'export PYTHONPATH=$PYTHONPATH:'"$(pwd)"'/companion/jetson' >> ~/.bashrc
```
- `ModemManager` có thể "chiếm" cổng `/dev/ttyACM*` vài giây đầu. Rule udev đã đặt `ID_MM_DEVICE_IGNORE`; nếu vẫn bị thì `sudo systemctl disable --now ModemManager`.
- Code Python tương thích **3.8+** (JetPack 5 / Ubuntu 20.04 trở lên). Chỉ cần thư viện `pyserial`.

### 4.2. Kiểm tra không cần ROS
```bash
python3 -m pixhawk_imu --port /dev/pixhawk_imu --rate 200 --csv imu_static.csv
```
Mỗi giây in một dòng:
```
 200 Hz | acc [ +0.02  -0.05  +9.80] m/s2 | gyr [+0.0003 -0.0002 +0.0001] rad/s | lost 0 crc 0
```
**Đạt khi:**
- Khoảng **200 Hz**.
- Đặt phẳng thì `acc z ≈ +9.81` (hệ FLU, giống Xsens). Chúc mũi xuống thì `acc x` âm. Lăn phải (cánh phải xuống) thì `acc y` dương. (Trục nào chĩa xuống đất thì đọc ra −g.)
- `lost` và `crc` gần như không tăng.

### 4.3. Node ROS 2 (thay `xsens_mti_node`)
```bash
python3 -m pixhawk_imu.ros2_node --ros-args -p port:=/dev/pixhawk_imu -p rate_hz:=200
```

| Driver Xsens (cũ) | Node Pixhawk (mới) | Ghi chú |
|---|---|---|
| `/imu/data` `sensor_msgs/Imu` | `/imu/data` `sensor_msgs/Imu` | `angular_velocity` + `linear_acceleration`, **FLU**, `orientation_covariance[0] = -1` (không có hướng) |
| `/imu/acceleration` `Vector3Stamped` | giống | |
| `/imu/angular_velocity` `Vector3Stamped` | giống | |
| `/imu/temperature` | giống (khoảng 2 Hz) | |
| `frame_id: imu_link` | `imu_link` | đổi bằng `-p frame_id:=...` |
| `/filter/quaternion`, `/imu/mag`… | **không có** | VIO chỉ dùng 6 trục; hướng do VIO tự ước lượng |

Tham số: `port`, `rate_hz`, `frame_id`, `topic_prefix`, `frame` (`flu`/`frd`), `mount_rpy_deg`, `accel_noise_density`, `gyro_noise_density`.

Chạy cả IMU lẫn cầu Ethernet bằng một lệnh:
```bash
ros2 launch companion/jetson/launch/pixhawk_imu_vio.launch.py pc_host:=192.168.10.1
```

### 4.4. API Python (cho VIO không dùng ROS)
```python
from pixhawk_imu import PixhawkImu
imu = PixhawkImu(port="/dev/pixhawk_imu", rate_hz=200)      # FLU như Xsens
imu.add_callback(lambda s: vio.feed_imu(s.t, s.acc, s.gyr))  # s.t: giây, đồng hồ Jetson
imu.start()
```
`s` là `XsensLikeSample(t, t_dev, acc, gyr, temp_c, seq, flags)`. Chỗ nào code cũ nhận mẫu từ SDK Xsens thì thay bằng callback này.

### 4.5. Đồng bộ thời gian (quan trọng cho VIO)
- **Bài toán:** mỗi gói tới Jetson với độ trễ USB thay đổi (0.5–5 ms). Nếu dùng giờ nhận gói làm timestamp thì IMU bị rung thời gian và VIO kém đi.
- **Cách làm** (`time_sync.py`):
  - Dùng **timestamp phần cứng của Pixhawk** (không rung).
  - Ước lượng `offset = giờ Jetson − giờ Pixhawk` bằng **đường bao dưới**: gói nào ít trễ nhất thì gần đúng nhất. Đường bao chỉ được tăng chậm theo trôi thạch anh (≤ 100 ppm), nên gai trễ không làm sai.
  - Offset thực dùng được **trượt dần** (≤ 1 ms/s), nên timestamp luôn **tăng đều** (VIO yêu cầu điều này).
  - 2 s đầu của mỗi phiên cho hiệu chỉnh nhanh. Pixhawk khởi động lại thì tự reset.
- **Đã test:** mô phỏng USB trễ 0.4–20 ms, có gai 30 ms, trôi 30 ppm trong 60 s. Dao động timestamp dưới 1.5 ms, timestamp luôn tăng.
- Node ROS 2 đóng dấu thời gian theo **ROS clock**. Driver camera phải dùng cùng đồng hồ hệ thống. Phần độ trễ USB còn lại (cố định, khoảng 1 ms) để VIO tự ước lượng (`estimate_td`, mục 5.3).

---

## 5. Đưa vào thuật toán VIO "y như dữ liệu Xsens"

### 5.1. Những gì giữ nguyên
- **Topic và kiểu message:** vẫn `/imu/data` (`sensor_msgs/Imu`, frame `imu_link`).
- **Hệ trục:** FLU, giống hệ cảm biến của Xsens. Đặt phẳng thì `az = +9.81`.
- **Đơn vị:** m/s² (lực riêng, có trọng lực) và rad/s.

→ VIO subscribe `/imu/data` thì **chỉ cần tắt driver Xsens và chạy node Pixhawk**. Nếu VIO dùng topic khác thì remap, ví dụ `-p topic_prefix:=/xsens/imu`.

### 5.2. Những gì PHẢI cập nhật trong cấu hình VIO

| Mục | Xsens (cũ) | Pixhawk MPU-6000 (mới) | Hành động |
|---|---|---|---|
| Nhiễu gyro | rất thấp (theo datasheet model Xsens đang dùng) | 0.005 °/s/√Hz = **8.7e-5 rad/s/√Hz** | Tăng `gyr_n` |
| Nhiễu gia tốc | rất thấp | 400 µg/√Hz = **3.9e-3 m/s²/√Hz** | Tăng `acc_n` |
| Bias random walk | ổn định | kém hơn, đổi theo nhiệt | Tăng `acc_w`, `gyr_w` |
| Tần số | theo cấu hình Xsens | `rate_hz` 200 (hoặc 250/500) | Đặt đúng trong config nếu VIO yêu cầu |
| Extrinsic camera–IMU | `T_cam_imu` cũ | **khác** (IMU đổi vị trí và hướng) | **Calib lại** (5.4) |
| Lệch thời gian cam–IMU `td` | ~0 | vài ms | Bật ước lượng online |

Giá trị khởi đầu gợi ý (lấy từ datasheet, nhân hệ số 5–10 vì rung khi bay):

**VINS-Fusion (`*.yaml`):**
```yaml
imu_topic: "/imu/data"
acc_n: 0.04        # m/s^2/sqrt(Hz)
gyr_n: 0.002       # rad/s/sqrt(Hz)
acc_w: 0.002
gyr_w: 4.0e-5
g_norm: 9.81
estimate_td: 1
td: 0.0
```

**OpenVINS (`kalibr_imu_chain.yaml`):**
```yaml
imu0:
  rostopic: /imu/data
  update_rate: 200.0
  accelerometer_noise_density: 0.04
  accelerometer_random_walk: 0.002
  gyroscope_noise_density: 0.002
  gyroscope_random_walk: 4.0e-5
```
(trong `estimator_config.yaml` bật `calib_camimu_dt: true`)

**Giá trị chuẩn hơn:** đặt Pixhawk đứng yên 2–3 giờ và ghi dữ liệu bằng `python3 -m pixhawk_imu --csv imu_static.csv` (hoặc `ros2 bag record /imu/data`). Sau đó chạy phân tích Allan variance (`allan_variance_ros` / `imu_utils`), rồi dùng kết quả nhân 2–3.

### 5.3. Thời gian
- **Timestamp:** IMU đã ở cùng đồng hồ với Jetson (mục 4.5). Camera cũng phải lấy timestamp theo đồng hồ hệ thống. Không dùng đồng hồ nội của camera nếu chưa đồng bộ.
- **Bật `estimate_td`** (VINS) hoặc `calib_camimu_dt` (OpenVINS) để VIO bù phần lệch cố định còn lại.

### 5.4. Calib lại camera–IMU (bắt buộc)
1. Ghi bag khoảng 60–90 s, lắc đều đủ 6 bậc tự do trước bảng AprilGrid:
   ```bash
   ros2 bag record /imu/data /camera/image_raw
   ```
2. Chạy **Kalibr** `kalibr_calibrate_imu_camera` (bag ROS 2 cần đổi sang ROS 1 bằng `rosbags-convert`). Dùng thông số nhiễu IMU ở mục 5.2.
3. Thay `body_T_cam0` (VINS) hoặc `T_imu_cam` (OpenVINS) bằng kết quả mới.

### 5.5. Nếu Pixhawk vừa là IMU cho VIO vừa điều khiển bay
- Module chạy song song với bộ điều khiển bay và không ảnh hưởng luồng bay (đã giải thích ở mục 3.1).
- Trong lúc stream, **telemetry ASCII qua USB bị tắt**. Theo dõi drone qua WiFi (ESP32 MAVLink) hoặc tắt stream khi cần dùng app GCS qua USB.

---

## 6. Jetson → PC qua Ethernet: VIO x, y, z + bản đồ điểm đặc trưng

### 6.1. Mạng
| Máy | IP tĩnh | Lệnh (ví dụ, interface `eth0`) |
|---|---|---|
| PC | `192.168.10.1/24` | Windows: Network adapter → IPv4. Linux: `sudo ip addr add 192.168.10.1/24 dev eth0` |
| Jetson | `192.168.10.2/24` | `sudo nmcli con mod "Wired connection 1" ipv4.method manual ipv4.addresses 192.168.10.2/24 && sudo nmcli con up "Wired connection 1"` |

Mở **UDP 14660** trên firewall của PC (Windows Defender Firewall → Inbound rule → UDP 14660).

### 6.2. Dữ liệu gửi đi (`vio_link`, UDP)
| Loại | Nội dung | Tần số |
|---|---|---|
| **POSE** | x, y, z [m], quaternion, vận tốc, timestamp VIO | mỗi lần VIO xuất odometry |
| **MAP REPLACE** | điểm đặc trưng 3D đang theo dõi (cửa sổ trượt) | ≤ 2 Hz |
| **MAP APPEND** | điểm đã cố định / bị loại khỏi cửa sổ → PC **tích lũy thành bản đồ** (gộp theo voxel 5 cm) | mỗi lần VIO xuất |
| **IMAGE** | ảnh có vẽ điểm đặc trưng (JPEG, rộng ≤ 640 px) | ≤ 5 Hz |

- Mỗi gói < 1472 byte, nên không bị phân mảnh IP.
- Mất gói UDP thì chỉ mất frame đó; viewer tự bỏ các phần chưa đủ.
- Bộ gửi không bao giờ làm VIO bị chặn.

### 6.3. Chạy trên Jetson
```bash
python3 -m vio_link.ros2_bridge --ros-args -p pc_host:=192.168.10.1 \
    -p odom_topic:=/vins_estimator/odometry \
    -p points_topic:=/vins_estimator/point_cloud \
    -p margin_topic:=/vins_estimator/margin_cloud \
    -p image_topic:=/vins_estimator/image_track
```

| VIO | odom_topic | points_topic | margin_topic | image_topic | cloud_type |
|---|---|---|---|---|---|
| VINS-Fusion (mặc định) | `/vins_estimator/odometry` | `/vins_estimator/point_cloud` | `/vins_estimator/margin_cloud` | `/vins_estimator/image_track` | `PointCloud` |
| OpenVINS | `/ov_msckf/odomimu` | `/ov_msckf/points_msckf` | `/ov_msckf/points_slam` | `/ov_msckf/trackhist` | `PointCloud2` |
| VIO tự viết (không ROS) | dùng trực tiếp `VioLinkSender` (bên dưới) | | | | |

Ảnh cần OpenCV (`sudo apt install python3-opencv`). Truyền `image_topic:=""` để tắt.

**VIO không dùng ROS:**
```python
from vio_link import VioLinkSender, MAP_REPLACE, MAP_APPEND
tx = VioLinkSender("192.168.10.1", 14660)
tx.send_pose(t_ns, (x, y, z), (qw, qx, qy, qz))
tx.send_map(t_ns, active_landmarks_xyz, MAP_REPLACE)
tx.send_map(t_ns, new_permanent_landmarks_xyz, MAP_APPEND)
tx.send_image_jpeg(t_ns, jpeg_bytes, w, h)
```

### 6.4. PC
```bash
pip install matplotlib pillow
```
```bash
python3 companion/pc/vio_viewer.py --csv flight1.csv
```
Viewer hiển thị:
- **x, y, z, yaw** và thời gian từ gói cuối (chữ đỏ khi mất link > 2 s).
- **Quỹ đạo 3D** (xanh lá).
- **Bản đồ điểm đặc trưng:** điểm đang theo dõi (cam) và bản đồ tích lũy (xanh dương).
- **Ảnh** điểm đặc trưng.

Thêm `--headless` để chỉ in ra màn hình và ghi CSV.

---

## 7. Kiểm thử

### 7.1. Tự động (không cần phần cứng)
```bash
cd companion && python3 -m unittest discover -s tests -v
```
13 bài test, **13/13 PASS**:

| Test | Kiểm tra |
|---|---|
| `test_c_firmware_encoder_matches_python_parser` | Biên dịch **chính `imu_stream.c` của firmware** trên máy host; parser Python đọc đúng (cả khi `seq` tràn u16) |
| `test_real_imu_stream_runtime_on_host` | Chạy phần runtime firmware với stub ChibiOS: trung bình 5 mẫu, timestamp giữa cửa sổ, **qua mốc tràn 32-bit**, tự tắt khi hết keep-alive |
| `test_roundtrip_and_byte_by_byte`, `test_text_garbage_and_corruption_resync` | Đọc từng byte; lẫn chữ CLI, rác, gói hỏng CRC vẫn đồng bộ lại |
| `test_frd_to_flu_like_xsens`, `test_mount_rotation` | Đặt phẳng → `+9.81` trên z (FLU); xoay theo cách gắn |
| `test_lower_envelope…`, `test_reset_on_device_reboot` | Đồng bộ đồng hồ (trễ, gai, trôi, khởi động lại) |
| `test_driver_over_pty` | Driver ↔ "Pixhawk giả" qua cổng serial ảo: 200 Hz, keep-alive, đếm mất mẫu, timestamp tăng đều, gửi `imu_stream 0` khi dừng |
| `test_pose_roundtrip`, `test_map_and_image_chunking_with_loss`, `test_pointcloud_msg_conversion` | Giao thức Ethernet, chia và ghép gói, PointCloud/PointCloud2 |
| `test_sender_to_viewer_over_udp` | Jetson → viewer qua UDP thật, gộp voxel, ghi CSV |

### 7.2. Thử trên phần cứng (theo thứ tự)
1. **Firmware:** nạp, mở app GCS hoặc terminal, gõ `imu_stream` → `rate=0`.
2. **USB:** cắm vào Jetson, chạy `ls -l /dev/pixhawk_imu`, rồi `python3 -m pixhawk_imu --rate 200`.
   - **Đạt:** khoảng 200 Hz, đặt phẳng thì `acc z ≈ +9.81`, đứng yên thì `gyr ≈ 0`, `lost`/`crc` không tăng trong 10 phút.
3. **Dấu trục:**
   - Chúc mũi xuống: `acc x < 0` (trục x chĩa xuống đất nên đọc ra −g).
   - Lăn phải (cánh phải xuống): `acc y > 0` (trục y hướng trái, chĩa lên trên).
   - Quay mũi sang trái (nhìn từ trên): `gyr z > 0`.
   - Cùng thao tác như với Xsens thì dấu phải **giống Xsens**.
4. **Rút/cắm lại cáp, khởi động lại Pixhawk:** driver tự kết nối lại sau khoảng 5 s, timestamp vẫn tăng đều.
5. **ROS 2:** `ros2 topic hz /imu/data` khoảng 200 Hz; `ros2 topic echo /imu/data --once` cho `frame_id: imu_link`.
6. **Allan variance** (khoảng 3 giờ đứng yên) → cập nhật thông số nhiễu (5.2).
7. **Kalibr** cam–IMU → cập nhật extrinsic (5.4).
8. **VIO:** cầm tay đi một vòng kín khoảng 20 m, so sai số điểm cuối với khi dùng Xsens.
9. **Ethernet:** ping `192.168.10.1` từ Jetson, chạy bridge và viewer. Thấy x/y/z cập nhật, bản đồ điểm tăng dần, có ảnh đặc trưng.
10. **Hai trường hợp đặc biệt:**
    - Rút cáp Ethernet: VIO trên Jetson **vẫn chạy bình thường**, viewer báo mất link.
    - Tắt node Jetson: sau 5 s, app GCS dùng lại được cổng USB.

---

## 8. Giới hạn & lưu ý
- **MPU-6000 nhiễu và nhạy rung hơn Xsens nhiều**, cần đệm chống rung và tinh chỉnh lại nhiễu IMU trong VIO. Chất lượng VIO có thể kém hơn khi còn dùng Xsens cho tới khi calib xong.
- **Không có hướng tuyệt đối** (Xsens có thể xuất quaternion có la bàn). Nếu VIO cũ dùng `orientation` của Xsens (ví dụ để khởi tạo yaw) thì cần sửa, vì `/imu/data` mới không có hướng (`orientation_covariance[0] = -1`).
- **Tần số tối đa 1000 Hz.** Gyro hiện dùng DLPF 188 Hz của MPU-6000 (theo `AGENTS.md`).
- Mục 4.3, 4.4 và 5 dành cho VIO chạy trên ROS (VINS-Fusion / OpenVINS). Thuật toán ISILAB **không dùng ROS**; cách nối với nó nằm ở **mục 9**.

---

## 9. Tích hợp vào thuật toán ISILAB VIO (MSCKF, `companion/jetson/vio/`)

### 9.1. Thuật toán gốc dùng Xsens như thế nào
Đọc từ repo `23020889-netizen/VIO`:
- **Đường dữ liệu cũ:** Xsens MTi-3 → ESP32-C6 (`firmware/esp32c6`, đảo trục x và z) → USB, dạng dòng chữ `[Xsens] R: P: Y: | Acc:[…] | Gyr:[…]` ở **50 Hz** → `vio_system/imu_stream.py`.
- **`ImuSample`:** `timestamp` (giờ nhận gói trên Jetson, `time.time()`), `accel` (m/s²), `gyro` (rad/s), **`rpy_deg`** (góc Euler do bộ lọc của Xsens tính).
- **MSCKF (`msckf.py`):**
  - Trọng lực thế giới `g = (0, 0, −9.81)`, nên lúc đứng yên `accel = R_wiᵀ(−g)`, tức **+9.81 trên trục z (FLU)**.
  - Dùng `rpy_deg` để **khởi tạo hướng** (`R.from_euler('xyz', rpy_deg)`).
  - Dùng `rpy_deg` để làm **phép đo hướng** trong mỗi bước truyền IMU (`_update_attitude`, sigma 1.5°/1.5°/5°).

→ Để thay Xsens "y như cũ", Pixhawk phải cung cấp **cả 6 trục lẫn tư thế**.

### 9.2. Những gì đã làm
| Bước | Ở đâu | Nội dung |
|---|---|---|
| 1 | Firmware `imu_stream` (protocol v2) | Gửi thêm **roll/pitch/yaw của Mahony AHRS** (cờ bit3), lấy ở mẫu giữa cửa sổ |
| 2 | `pixhawk_imu/frames.py` | Đổi tư thế FRD/NED sang quy ước của MSCKF: `(roll, pitch, yaw) → (roll, −pitch, −yaw)` (FLU trong thế giới z-up) |
| 3 | `vio/vio_system/pixhawk_imu_stream.py` | `PixhawkImuStream`: **cùng giao diện** với `ImuStream`, trả về đúng `ImuSample` |
| 4 | `vio/vio_system/main_vio.py` | `--imu-source pixhawk` (mặc định), `--imu-rate` (mặc định 100 Hz), sigma yaw 10° cho Pixhawk (yaw lấy từ la bàn) |
| 5 | `vio/vio_system/pc_link.py` + `--pc-host` | Mỗi khung gửi x, y, z + quaternion + vận tốc; ≤ 1 Hz bản đồ voxel dày đặc; ≤ 2 Hz điểm đặc trưng KLT 3D (theo độ sâu Xtion, PC tích lũy thành bản đồ); ≤ 5 Hz ảnh KLT |

### 9.3. Kiểm chứng (`cd companion/jetson/vio && python3 -m pytest -q tests`)
Kết quả: **41 passed, 3 skipped**.
- **20 bộ tư thế ngẫu nhiên:** `R_wi` mà MSCKF dựng từ `rpy_deg` của Pixhawk dự đoán **đúng tuyệt đối** gia tốc mà Pixhawk gửi (sai số < 1e-9). Tức là quy ước trục và tư thế khớp với mô hình trọng lực của MSCKF.
- Cách khởi tạo bằng gia tốc của MSCKF cho **cùng roll/pitch** với tư thế Pixhawk.
- **Pixhawk giả lập qua cổng serial ảo → `PixhawkImuStream`:** khoảng 100 Hz, `tag = "Pixhawk"`, timestamp theo `time.time()` và luôn tăng, `get_between` đúng nửa khoảng (t0, t1].
- **MSCKF thật**, bo mạch nghiêng đứng yên 2.5 s: tư thế khởi tạo đúng (sai lệch < 0.5°), vận tốc < 0.05 m/s, trôi vị trí < 5 cm.
- **`PcLink` → viewer PC:** đúng x, y, z, yaw, số điểm đặc trưng, bản đồ voxel, điểm đặc trưng 3D và ảnh.

### 9.4. Chạy thật
```bash
python3 companion/jetson/vio/run_vio.py --mode xtion --port /dev/pixhawk_imu --imu-rate 100 \
    --cam-imu-preset forward_flu --pc-host 192.168.10.1 --jetson --headless
```
```bash
python3 companion/pc/vio_viewer.py
```

**Lưu ý:**
- **Extrinsic camera–IMU:** IMU giờ là Pixhawk, ở vị trí và hướng khác Xsens. Phải đo lại `--extrinsic-x/y/z` và hướng (`--cam-imu-preset forward_flu` nếu Pixhawk đặt phẳng, mũi tên hướng về phía camera nhìn), hoặc dùng `--extrinsic-rpy` từ Kalibr.
- **Hiệu chuẩn la bàn Pixhawk trước khi chạy** (tab CAL của app GCS). Nếu yaw vẫn nhảy, MSCKF sẽ tự loại phép đo đó (đếm vào `stats["att_rejected"]`).
- **Tần số IMU:** 100 Hz là mức cân bằng cho Python trên Jetson Nano. Dùng `--profile` để xem thời gian từng công đoạn trước khi tăng lên 200 Hz.
- **Quay lại Xsens:** `--imu-source xsens --port /dev/ttyACM0`; code ESP32-C6 cũ vẫn ở repo gốc.

## 10. Xsens MTi-3 cắm thẳng USB vào Jetson (bỏ ESP32) — nguồn IMU mặc định

Đường cũ: Xsens MTi-3 → UART → ESP32-C6 → USB, gửi dạng dòng chữ 50 Hz → `imu_stream.py`.
Đường mới: **Xsens MTi-3 (bo MTi 1-series DK) → cáp USB-A ↔ micro-USB → Jetson**. Jetson đọc thẳng giao thức nhị phân Xbus, không cần ESP32.

### 10.1. Phần cứng
- Công tắc *Peripheral selection* trên bo DK: **UART full duplex** (PSEL0 = 0, PSEL1 = 0). Khi cắm USB, bo tự chuyển sang giao tiếp USB (theo user manual DK, bảng 3).
- Jetson nhận thiết bị Xsens **VID `0x2639`** qua driver kernel `ftdi_sio` hoặc `xsens_mt`, thành `/dev/ttyUSB*`. Cài udev để có tên cố định `/dev/xsens_imu`:
  ```bash
  sudo cp companion/jetson/udev/99-xsens-imu.rules /etc/udev/rules.d/ && sudo udevadm control --reload-rules && sudo udevadm trigger
  ```
  Nếu `lsusb` thấy `2639:xxxx` mà không có `/dev/ttyUSB*`:
  ```bash
  sudo modprobe ftdi_sio && echo 2639 0300 | sudo tee /sys/bus/usb-serial/drivers/ftdi_sio/new_id
  ```
- Phải tắt MT Manager hoặc mọi chương trình khác đang mở cổng này.

### 10.2. Phần mềm
| File | Nội dung |
|---|---|
| `companion/jetson/xsens_imu/xbus.py` | Đóng/giải khung Xbus (`FA FF MID LEN … CS`, độ dài mở rộng), bộ tách luồng tự đồng bộ lại khi gặp rác hoặc checksum sai, giải mã MTData2: PacketCounter, **SampleTimeFine 10 kHz**, Euler (hoặc quaternion), gia tốc, vận tốc góc, StatusWord |
| `companion/jetson/xsens_imu/driver.py` | `XsensImu`: tự dò cổng (VID 2639 / `/dev/xsens_imu`). Gửi `GoToConfig` → `SetOutputConfiguration` (100 Hz) → `GoToMeasurement` và chờ ACK. Đổi đồng hồ thiết bị sang `time.time()` (`DeviceClockSync`). Đếm mất gói, bão hòa cảm biến. Tự kết nối lại |
| `companion/jetson/vio/vio_system/xsens_usb_stream.py` | `XsensUsbStream`: **cùng giao diện** với `ImuStream` / `PixhawkImuStream`, trả `ImuSample(tag="Xsens")` |
| `main_vio.py` | `--imu-source xsens_usb` (**mặc định**), `--imu-rate 50/100`, `--xsens-keep-config` |

**Hệ trục giữ y hệt firmware ESP32** (`xsens_mti.cpp`):
- Đảo trục X và Z.
- `roll' = −(roll ∓ 180)`, `pitch' = −pitch`, `yaw` giữ nguyên.

Nhờ vậy extrinsic camera–IMU và tham số MSCKF đã chỉnh với đường ESP32 vẫn dùng được. Test kiểm chứng quy ước này khớp chính xác mô hình trọng lực của MSCKF. Phần yaw tương đương xoay hệ thế giới 180°, không ảnh hưởng đến kết quả.

**Hơn đường ESP32:**
- **100 mẫu thật/giây.** ESP32 lấy giá trị mới nhất lặp lại ở 50 Hz.
- Timestamp theo đồng hồ của cảm biến, không bị trễ dao động của USB và dòng chữ.
- Có checksum, đếm được gói mất.

**Lưu ý:**
- `SetOutputConfiguration` **được lưu vào bộ nhớ của MTi** (giữ sau khi tắt nguồn). Dùng `--xsens-keep-config` nếu muốn giữ cấu hình đặt bằng MT Manager. Khi đó cấu hình phải có gia tốc (0x4020), rate of turn (0x8020), nên có Euler (0x2030) và SampleTimeFine (0x1060).
- Ở 115200 baud, gói 100 Hz chiếm khoảng 54% băng thông. MTi 1-series xuất tối đa 100 Hz.

### 10.3. Chạy
Kiểm tra nhanh: phải thấy khoảng 100 Hz, `|a| ≈ 9.81`, `lost = 0`.
```bash
cd companion/jetson && python3 -m xsens_imu --port /dev/xsens_imu
```
Chạy VIO (Xsens đặt phẳng, mũi tên X cùng hướng camera nhìn):
```bash
python3 companion/jetson/vio/run_vio.py --mode xtion --port /dev/xsens_imu --xsens-axes native \
    --cam-imu-preset forward_flu --pc-host 192.168.10.1 --jetson --headless
```
`--xsens-axes esp32` (mặc định) giữ hệ trục đảo X/Z của ESP32. Hệ này tương đương Xsens bị lật 180°, nên chỉ dùng khi Xsens lắp như trên rig ESP32 cũ. Lúc khởi động chương trình in ra trục nào đang hướng lên và gợi ý tùy chọn đúng.
Nguồn khác:
- `--imu-source pixhawk --port /dev/pixhawk_imu`: Pixhawk.
- `--imu-source xsens --port /dev/ttyACM0`: qua ESP32 như cũ.

### 10.4. Kiểm thử (`cd companion/jetson/vio && python3 -m pytest -q tests`)
Kết quả: **71 passed, 3 skipped** (thêm 30 test trong `tests/test_xsens_usb.py`).
- Checksum khớp lệnh `FA FF 10 00 F1` của repo gốc.
- Bộ tách gói vượt qua rác, checksum sai và dữ liệu bị cắt nhỏ. Xử lý đúng khung độ dài mở rộng, gói chỉ có quaternion, và SampleTimeFine tràn số 32 bit.
- Quy ước trục giống ESP32. 20 tư thế ngẫu nhiên đều khớp mô hình trọng lực MSCKF (sai số < 1e-9).
- **MTi-3 giả lập nói Xbus qua pty:**
  - Thứ tự lệnh đúng (`GoToConfig`, `SetOutputConfiguration`, `GoToMeasurement`), xuất 100 Hz.
  - Timestamp luôn tăng, kể cả khi đồng hồ thiết bị tràn số.
  - **MSCKF thật** đứng yên 2.5 s: trôi dưới 5 cm, vận tốc dưới 0.05 m/s.

Chưa thử trên phần cứng thật.

## 11. Phân tích log thử nghiệm đầu tiên và các sửa đổi

### 11.1. Log (`vio_trajectory_6dof.csv` 1480 khung, `vio_point_cloud.ply`)
| Khung | Hiện tượng |
|---|---|
| 0–258 | Đứng yên, lệch khoảng 0.3 m: ổn |
| 258–433 | Di chuyển ngắn, nhưng vị trí chạy **thẳng một hướng 0.6 m/khung, tổng 77 m**. Vận tốc bám ở mức kẹp `max_speed = 5 m/s` |
| 433 | **Nhảy 26 m** khi ZUPT kéo vận tốc về 0, vị trí bị kéo theo qua hiệp phương sai |
| 433–1480 | Trôi chậm thêm khoảng 6 m |

Bản đồ đầy đúng giới hạn **35 000 điểm**, rải dọc quỹ đạo ảo.

**Kết luận:** trong lúc di chuyển, **không có cập nhật camera nào được chấp nhận**. IMU tích phân một mình: chỉ 1° sai tư thế cũng làm lọt 0.17 m/s² trọng lực vào vận tốc.

**Nguyên nhân có thể:**
- Vật quá gần (< 0.5 m), Xtion không có độ sâu.
- Sai xoay camera–IMU (`identity` mặc định; hệ `esp32` là Xsens lật 180°).
- Webcam + MiDaS (không có độ sâu mét thật).
- Lệch thời gian camera–IMU.

### 11.2. Sửa đổi
| Vấn đề | Sửa |
|---|---|
| Trôi khi mất thị giác | `MSCKF.end_frame()`: quá `--vision-timeout` (1 s) không có cập nhật RGB-D/MSCKF/ZUPT thì mỗi khung thêm phép đo "vận tốc ≈ 0" (σ 0.3 m/s), ngừng ghi bản đồ, in cảnh báo kèm số đặc trưng / độ sâu / PnP inlier. `--max-speed` mặc định 2 m/s |
| Không đọc được nguyên nhân từ log | `vio_log.csv` từng khung: t, dt, FPS, x y z, roll pitch yaw, vận tốc, đứng yên, `vision_ok`, số đặc trưng / có độ sâu / PnP inlier / quang sai, số cập nhật dùng/từ chối, số mẫu IMU, trễ IMU. Tóm tắt bằng `tools/analyze_vio_log.py vio_log.csv --plot out.png` |
| Hệ trục Xsens khi cắm USB | `--xsens-axes native` (hệ của Xsens) hoặc `esp32`. Lúc khởi động in trục hướng lên và gợi ý |
| Ảnh trên PC chậm | `vio_viewer.py` cũ xóa và vẽ lại khoảng 22 000 điểm 3D mỗi lần (≈ 390 ms/lần). Bản mới giữ artist, giới hạn khoảng 10 000 điểm, vẽ 3D 2 Hz, ảnh và chữ blit 10 Hz (≈ 35 ms/lần) |

**Kiểm thử (`tests/test_drift_guard.py`):**
- Mô phỏng lại log, vật thể không có độ sâu và tư thế sai 1°, trong 17.5 s:
  - **Không có chống trôi:** 2.96 m/s, trôi 25.6 m.
  - **Có chống trôi:** 0.14 m/s, trôi 0.02 m. Bản đồ không ghi điểm sai.
- Script phân tích chỉ đúng nguyên nhân "không có độ sâu".

Tổng: **80 passed, 3 skipped**; `companion/tests` **14/14**. Chưa thử trên phần cứng.
