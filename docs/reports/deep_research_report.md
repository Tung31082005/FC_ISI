# BÁO CÁO PHÂN TÍCH KỸ THUẬT TOÀN DIỆN
## Kiến Trúc Hệ Thống Drone, Phần Mềm Tự Hành Và Lộ Trình Lập Trình Chuyên Sâu
> **Tài liệu nguồn:** Nguồn số 5 trong cuốn sổ tay *Kiến Trúc và Lập Trình Drone Tự Hành* (NotebookLM)  
> **Dự án:** Flight-Controller (UAV Autonomous Flight System)  
> **Ngày lập:** 19/11/2026

---

## 1. Tổng Quan Kiến Trúc Phân Tầng Của Hệ Thống Drone Tự Hành

Hệ thống điều khiển drone tự hành hiện đại được chuẩn hóa theo mô hình phân tầng nghiêm ngặt nhằm tách biệt giữa việc điều khiển thời gian thực gắt gao (Hard Real-Time Control) và các tác vụ tính toán thông minh phức tạp (High-Level Autonomy).

```text
+-------------------------------------------------------------------------+
|                  TẦNG OFFBOARD / MÁY TÍNH ĐỒNG HÀNH                     |
|  (NVIDIA Jetson / Raspberry Pi 5 - Linux Ubuntu 22.04 / 24.04 + ROS 2)  |
|  - Thị giác máy tính, Visual Odometry (VIO), RTAB-Map, Nav2             |
|  - Hoạch định quỹ đạo 3D tránh vật cản (Trajectory Planning)            |
|  - Giao tiếp 4G/5G / WiFi Mesh / Cloud Telemetry                        |
+-------------------------------------------------------------------------+
                                    |
      [uXRCE-DDS / MAVLink 2.4 / Ethernet / High-Speed UART]
                                    v
+-------------------------------------------------------------------------+
|                    TẦNG FIRMWARE AUTOPILOT (FCU)                         |
|  (Pixhawk FMUv6X / STM32H7 / STM32F4 - RTOS: NuttX hoặc ChibiOS)        |
|  - Bộ ước lượng trạng thái: EKF3 / EKF2 (Quaternion 6-DOF)              |
|  - Bộ điều khiển phản hồi kín: Vòng lặp PID (Angular Rate, Angle, Pos)  |
|  - Hệ thống an toàn Fail-safe (RTL, Pin yếu, Mất link, Geofence)        |
+-------------------------------------------------------------------------+
                                    |
         [DroneCAN / UAVCAN / SPI / I2C / DShot / PWM]
                                    v
+-------------------------------------------------------------------------+
|                       TẦNG CẢM BIẾN & CƠ CẤU CHẤP HÀNH                  |
|  - Cảm biến: Dual IMU chống rung (ICM42688P), Barometer (MS5611),        |
|               Magnetometer (RM3100), GNSS RTK đa băng tần.              |
|  - Động cơ: ESC DShot600 / DroneCAN ESC + Brushless Motor + Servos.     |
+-------------------------------------------------------------------------+
```

---

## 2. So Sánh Chuyên Sâu: PX4 Autopilot và ArduPilot

### 2.1. Kiến Trúc Phần Mềm (Software Architecture)
- **PX4 Autopilot (Kiến trúc Vi nhân - Micro-kernel):**
  - Vận hành trên nền **NuttX RTOS** tuân thủ chuẩn POSIX.
  - Các mô-đun (cảm biến, điều khiển, truyền thông) hoạt động như các tiến trình độc lập, giao tiếp phi tập trung qua cơ chế Publish/Subscribe của **uORB (Micro Object Request Broker)**.
  - *Ưu điểm:* Độ tin cậy cao, nếu một driver cảm biến gặp lỗi và dừng lại, toàn bộ nhân hệ thống và các vòng điều khiển khác vẫn tiếp tục chạy; cực kỳ thuận lợi để phát triển thuật toán mới.
- **ArduPilot (Kiến trúc Khối đơn - Monolithic):**
  - Chạy chủ yếu trên **ChibiOS** (hoặc Linux/NuttX), thiết kế hướng đối tượng (C++) với các thư viện tĩnh liên kết chặt chẽ.
  - *Ưu điểm:* Tối ưu hóa cực đại xung nhịp vi xử lý và bộ nhớ RAM/Flash, hỗ trợ một số lượng khổng lồ các loại khung bay (Fixed-wing, Quad, Hexa, VTOL QuadPlane, Tailsitter, Submarine, Rover, Tracker...).

### 2.2. Giấy Phép Bản Quyền (Licensing) & Khả Năng Thương Mại Hóa
- **PX4 Autopilot: BSD 3-Clause**
  - Cho phép doanh nghiệp đóng mã nguồn (Proprietary / Closed-source), sửa đổi thuật toán điều khiển bay và bán sản phẩm thương mại mà không bị ràng buộc phải công khai mã nguồn.
  - Đây là lý do PX4 được các tập đoàn lớn, nhà thầu quốc phòng và startup công nghệ cao (Auterion, Skydio, NXP, Sony) lựa chọn.
- **ArduPilot: GPLv3 (General Public License v3)**
  - Quy định bắt buộc: Bất kỳ ai phân phối thiết bị hoặc nhúng firmware ArduPilot có sửa đổi đều **bắt buộc phải công khai toàn bộ mã nguồn** tương ứng theo chuẩn GPL.
  - Cách lách luật của doanh nghiệp: Giữ nguyên ArduPilot chuẩn trên FCU và đưa toàn bộ thuật toán độc quyền lên máy tính đồng hành (Companion Computer) giao tiếp qua MAVLink hoặc nhúng qua Lua Scripting.

### 2.3. Hệ Sinh Thái Công Cụ & Thư Viện SDK
| Nền tảng | Giao thức truyền tin | Bộ SDK Lập trình | Ứng dụng Mặt đất (GCS) | Tích hợp ROS |
| :--- | :--- | :--- | :--- | :--- |
| **PX4** | MAVLink 2.4, uORB, uXRCE-DDS | **MAVSDK** (C++, Python, Swift, Java/Kotlin) - thiết kế hướng bất đồng bộ (async/await) | **QGroundControl (QGC)** | **Native uXRCE-DDS** (kết nối trực tiếp ROS 2 DDS không qua chuyển đổi) |
| **ArduPilot** | MAVLink 2.4, DroneCAN | **DroneKit-Python**, MAVProxy, Pymavlink | **Mission Planner**, QGC | **MAVROS**, AP_DDS |

---

## 3. Không Gian Lập Trình Tự Hành & Kết Nối ROS 2

### 3.1. Cầu Nối Thời Gian Thực uXRCE-DDS (PX4 $\leftrightarrow$ ROS 2)
Trước đây, việc kết nối Autopilot với ROS đòi hỏi phải chạy gói `MAVROS` (dịch tin từ MAVLink sang ROS topics và ngược lại), gây trễ từ 10-30ms và tiêu tốn nhiều tài nguyên CPU.
- Với chuẩn **uXRCE-DDS (Micro eXtensible and Reduced-Cost Enterprise DDS)**:
  - Máy tính nhúng (Jetson) chạy `Micro-XRCE-DDS-Agent`.
  - PX4 chạy `uxrce_dds_client` nhúng trong firmware, giao tiếp qua cổng UART tốc độ cao (921600 baud hoặc 3Mbps) hoặc Ethernet.
  - Các uORB topics như `vehicle_odometry`, `trajectory_setpoint`, `vehicle_status` được ánh xạ 1:1 sang ROS 2 topics với độ trễ micro-giây (< 2ms).

### 3.2. Chuẩn Mạng Cảm Biến DroneCAN / UAVCAN
- Thay thế các chuẩn giao tiếp cũ (PWM, I2C, UART) vốn dễ bị nhiễu do xung điện từ động cơ.
- DroneCAN truyền dữ liệu vi sai trên đường bus CAN 2 dây (CAN_H, CAN_L) với tốc độ 1Mbps, hỗ trợ cắm nóng (Hot-plug), truyền telemetry hai chiều từ ESC (đo nhiệt độ FET, RPM động cơ, dòng tiêu thụ từng pha).

### 3.3. Quy Trình Kiểm Thử & Mô Phỏng
- **SITL (Software-In-The-Loop):**
  - Chạy code firmware PX4/ArduPilot nguyên bản dưới dạng tiến trình Linux x86_64.
  - Kết nối với môi trường vật lý **Gazebo Harmonic (Gz-Sim)** hoặc **AirSim / Isaac Sim**.
  - Cho phép kiểm thử 100% thuật toán tránh vật cản, lập bản đồ SLAM và logic Fail-safe trước khi ráp lên phần cứng.
- **HITL (Hardware-In-The-Loop):**
  - Nạp firmware thật vào bo mạch Pixhawk / STM32.
  - Máy tính mô phỏng đóng vai trò cấp dữ liệu cảm biến ảo (IMU, Baro, GPS) vào cổng USB/UART của bo mạch và đọc tín hiệu điều khiển động cơ ra để tính động lực học.

---

## 4. Hệ Sinh Thái Drone Thương Mại (DJI Enterprise)

### 4.1. DJI Mobile SDK v5 (MSDK v5)
- **Kiến trúc phát triển:** Tối ưu hóa chuyên biệt cho Android (hỗ trợ Kotlin và Android Jetpack).
- **Hỗ trợ phần cứng:** DJI Mavic 3 Enterprise Series, Matrice 30 Series (M30/M30T), Matrice 300/350 RTK, DJI Dock.
- **Mô hình kiến trúc Plugin:**
  - Cho phép lập trình viên tạo module UI/logic nhúng trực tiếp vào ứng dụng thương mại tiêu chuẩn **DJI Pilot 2**.
  - Kế thừa toàn bộ giao diện điều khiển bay, camera, bản đồ và cảnh báo không phận của DJI mà không cần tự xây dựng lại toàn bộ ứng dụng từ đầu.
- **Định dạng nhiệm vụ bay WPML:**
  - Sử dụng định dạng KML mở rộng (KMZ) chứa file `template.kml` và `waylines.wpml`.
  - Hỗ trợ lập trình chính xác góc chúc gimbal, tốc độ cửa trập, hành động chụp ảnh ngắt quãng, định tuyến bay 3D địa hình.

### 4.2. DJI Payload SDK (PSDK) & Cloud API
- **PSDK (C SDK nguồn mở - MIT License):**
  - Chạy trên bo mạch vi điều khiển (STM32) hoặc máy tính Linux (Jetson/Raspberry Pi) gắn trên ngàm SkyPort / X-Port của drone.
  - Hỗ trợ kênh dữ liệu **MOP (Mobile to Payload)** truyền lệnh điều khiển giữa màn hình điều khiển tay cầm và cảm biến chuyên dụng (camera nhiệt, loa phóng thanh, máy đo khí, cánh tay robot).
- **DJI Cloud API:**
  - Giao thức định dạng JSON dựa trên MQTT / WebSocket / HTTPS.
  - Cho phép trạm điều khiển từ xa tự động hoá việc ra lệnh cất cánh, nhận luồng video H.264/H.265 trực tiếp từ trạm sạc tự động **DJI Dock 1 / Dock 2**.

---

## 5. Giáo Trình & Khóa Học Học Thuật Tiêu Biểu

1. **Giáo trình lý thuyết kinh điển:**
   - *Small Unmanned Aircraft: Theory and Practice* - Tác giả: Randal W. Beard & Timothy W. McLain (Đại học Brigham Young - BYU). Giáo trình chuẩn quốc tế về động lực học máy bay, ma trận xoay Euler, Quaternion, điều khiển LQR/PID và định vị EKF.
2. **Sách lập trình thực hành:**
   - *ROS 2 for Drones: Designing Navigation Stacks for Autonomous Aerial Vehicle* (Rion Frost, 2026).
   - *ROS Drone Programming 101: Build Autonomous UAVs with Python and ROS* (Kalen Virell, 2025).
   - *Master ROS Drone Programming: Step-by-Step Guide with Python* (Kaelorn Ranyue, 2025).
3. **Khóa học quốc tế:**
   - **MIT VNAV (Visual Navigation for Autonomous Vehicles):** Khóa học của Giáo sư Luca Carlone (MIT SPARK Lab) về SLAM thị giác, tối ưu đồ thị (Factor Graphs) cho UAV.
   - **The Construct ROS:** Khóa đào tạo lập trình thực chiến Drone với ROS 2 và Gazebo.
