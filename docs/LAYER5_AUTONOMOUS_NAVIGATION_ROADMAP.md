# LỘ TRÌNH KỸ THUẬT TẦNG 5: ĐIỀU HƯỚNG TỰ HÀNH & AN TOÀN PHI HÀNH
**(Autonomous Navigation, Position Hold, RTL Autopilot & Flight Readiness)**

> **Tham chiếu chuẩn kiến trúc hàng không:**
> - **PX4 Autopilot:** `mc_pos_control` (Multicopter Position/Velocity Controller), `navigator` (Mission & RTL Engine), `LandDetector` (Tiếp đất an toàn), `sensor_mag` (Mag Calibration).
> - **ArduPilot:** `AC_PosControl` (Horizontal Position & Velocity Leash), `AP_Arming` (Chốt chặn an toàn).
> - **Tần số điều khiển vòng lặp:**
>   - **Vòng điều khiển vị trí ngang (Position Hold / Loiter @ 50Hz):** Tính toán vận tốc mục tiêu $\mathbf{v}_{\text{target}}$ và gia tốc mong muốn $\mathbf{a}_{\text{target}} \rightarrow$ Roll/Pitch Setpoint.
>   - **Máy trạng thái điều hướng (Waypoint & RTL Autopilot @ 10Hz):** Quản lý tọa độ Home, trần bay an toàn Geofence, hành trình RTL 5 bước và tự động hạ cánh (Auto-Land).
>   - **GCS Calibration Subsystem (Aero-Rust GCS):** Hồi quy cầu Kasa $4 \times 4$ tính toán Hard-Iron offsets ghi thẳng vào chip FRAM FM25V02A.

---

## 1. Kiến Trúc Điều Hướng Phân Tầng (Cascaded Navigation Architecture)

```mermaid
flowchart TD
    subgraph SENSORS ["Tầng 3: Ước Lượng Trạng Thái (State Estimation)"]
        IMU["MPU-6000 @ 1000Hz"] --> AHRS["Mahony AHRS (Quaternion / Heading)"]
        BARO["MS5611 @ 50Hz"] --> ALT_KF["Altitude KF (z, vz)"]
        GPS["U-blox M8N @ 5Hz"] --> POS_KF["Position KF (x, y, vx, vy NED)"]
    end

    subgraph TANG5 ["TẦNG 5: ĐIỀU HƯỚNG TỰ HÀNH & AN TOÀN (LAYER 5)"]
        HOME["Quản lý Home Position & Geofence"] --> RTL["RTL Autopilot (Hành trình 5 bước @ 10Hz)"]
        MISSION["Waypoint Mission Planner"] --> L1_NAV["Bộ điều hướng L1 Guidance"]
        RTL --> POS_CTRL["Position Controller (Loiter Mode @ 50Hz)"]
        L1_NAV --> POS_CTRL
        POS_CTRL --> VEL_PID["Vòng PID Vận tốc (vx, vy -> a_des)"]
        VEL_PID --> ROT["Phép chiếu gia tốc sang Góc nghiêng Roll/Pitch Setpoint"]
    end

    subgraph TANG4 ["Tầng 4: Bộ Điều Khiển Vòng Kín (Layer 4 - Đã hoàn thành)"]
        ROT --> ATT_CTRL["Attitude Controller (250Hz)"]
        ALT_KF --> ALT_CTRL["Altitude Hold PID (50Hz)"]
        ATT_CTRL --> RATE_CTRL["Rate Controller (1000Hz)"]
        ALT_CTRL --> MIXER["Quad-X Mixer & AirMode"]
        RATE_CTRL --> MIXER
        MIXER --> PWM["Direct PWM Timer AUX 1-4 (900 - 2000µs)"]
    end

    subgraph GCS ["Aero-Rust GCS (Trạm Mặt Đất 60 FPS)"]
        CALIB["Wizard Hiệu Chuẩn 3D (La bàn, Accel, RC)"] --> FRAM["Chip nhớ FRAM FM25V02A (Sector 2)"]
        BENCH["Bảng Kiểm Tra Động Cơ & Failsafe"]
    end
```

---

## 2. Phân Định Quy Chuẩn An Toàn: Bench Test vs Real Flight Test

| Hạng mục | Kiểm thử trên bàn (Bench Test - Tháo cánh quạt) | Khi nào cần bay thực tế (Real Flight)? |
|---|---|---|
| **Mục 1: Position Hold** | ✅ **Test trên bàn:** Mô phỏng vị trí GPS ảo bằng Python, đo góc nghiêng Roll/Pitch tự bù. | 🚁 **Bay ngoài trời:** Thả cần lái giữa trời, drone tự đứng yên trong gió $\le 4\text{m/s}$. |
| **Mục 2: RTL & Auto-Land** | ✅ **Test trên bàn:** Tắt tay điều khiển RC, đo quy trình leo cao $\rightarrow$ quay đầu $\rightarrow$ hạ ga. | 🚁 **Bay thực địa:** Bật công tắc RTL ở cự ly cách Home 30m, drone tự bay về điểm cất cánh. |
| **Mục 3: Calibration Wizard** | ✅ **100% Test trên bàn:** Xoay máy bay 360° thu mẫu từ trường, tính Hard-Iron lưu FRAM. | ❌ Không cần bay. |
| **Mục 4: Prop-off Bench Test** | ✅ **Bắt buộc 100% trên bàn:** Kiểm tra thứ tự và chiều quay 4 động cơ trước khi lắp cánh. | 🚁 **Chuyến bay đầu tiên (Maiden Flight):** Bay treo Hover 1m chế độ ALT_HOLD. |

---

## 3. Các Mục Lớn Triển Khai Trong Tầng 5

### 📌 MỤC 1: Bộ Điều Khiển Giữ Vị Trí Ngang (Position Hold / Loiter Controller @ 50Hz)
- [ ] **Vòng ngoài kiểm soát vị trí (Position P-Loop):**
  - Tính sai số vị trí trong hệ tọa độ phẳng NED:
    $$\mathbf{e}_{\text{pos}} = \mathbf{p}_{\text{target}} - \mathbf{p}_{\text{NED}}$$
  - Sinh ra vector vận tốc mục tiêu:
    $$\mathbf{v}_{\text{target}} = K_{p, \text{pos}} \cdot \mathbf{e}_{\text{pos}}$$
  - Kẹp bão hòa hình cầu: $\|\mathbf{v}_{\text{target}}\| \le v_{\max} = 5.0\text{ m/s}$.
- [ ] **Vòng trong kiểm soát vận tốc (Velocity PID Loop):**
  - Tính sai số vận tốc: $\mathbf{e}_{\text{vel}} = \mathbf{v}_{\text{target}} - \mathbf{v}_{\text{NED}}$.
  - Bộ điều khiển PID 2 trục độc lập (North, East) tính toán vector gia tốc mong muốn $\mathbf{a}_{\text{target}} = [a_N, a_E]$.
  - Tích hợp **Anti-Windup có điều kiện**: Khóa tích phân khi lực nghiêng đã đạt giới hạn bão hòa $25^\circ$.
- [ ] **Chuyển đổi gia tốc sang góc nghiêng Roll/Pitch Setpoint:**
  - Xoay vector gia tốc từ hệ NED sang hệ Body Frame theo góc Heading hiện tại $\psi$:
    $$\begin{aligned}
    a_{X, \text{body}} &= \cos\psi \cdot a_N + \sin\psi \cdot a_E \\
    a_{Y, \text{body}} &= -\sin\psi \cdot a_N + \cos\psi \cdot a_E
    \end{aligned}$$
  - Tính góc nghiêng chính xác (không dùng xấp xỉ góc nhỏ):
    $$\theta_{\text{sp}} = -\text{atan2}(a_{X, \text{body}}, g), \quad \phi_{\text{sp}} = \text{atan2}(a_{Y, \text{body}}, g)$$
  - Kẹp góc nghiêng tối đa $25.0^\circ$.
- [ ] **Vùng chết điều khiển (Stick Override Deadband $\pm 10\%$):**
  - Khi gạt cần $> \pm 10\%$, chuyển sang chế độ Position Override (lái tự do theo vận tốc).
  - Khi buông cần về giữa, tự động chốt vị trí hiện tại làm $\mathbf{p}_{\text{target}}$ mới.
- [ ] **Kiểm thử đối kháng & Đo kiểm:** Viết script `tests/test_position_controller.py`, kiểm chứng 5 ca test đối kháng (kháng gió thổi dạt, khử góc Yaw xoay 4 hướng, anti-windup, bão hòa góc nghiêng).

---

### 📌 MỤC 2: Điều Hướng Waypoint & Tự Động Quay Về (RTL Autopilot & Land Detector @ 10Hz)
- [ ] **Quản lý tọa độ xuất phát (Home Position Manager):**
  - Tự động chốt tọa độ Home (Lat, Lon, Alt) khi Arm nếu GPS Fix $\ge 8$ vệ tinh và $HDOP < 1.5$.
  - Cảnh báo còi Buzzer từ chối Arm nếu chưa khóa được Home Position khi chọn chế độ bay tự hành.
- [ ] **Bộ điều hướng đường cong L1 (L1 Navigation Algorithm):**
  - Dẫn đường theo vector nối 2 Waypoint, triệt tiêu sai số lệch làn (Cross-track error) dưới tác động của gió ngang.
- [ ] **Máy trạng thái tự động quay về (RTL 5-Step State Machine):**
  - **Bước 1 (Climb):** Leo thẳng đứng lên độ cao an toàn $15\text{m}$ (nếu đang thấp hơn 15m).
  - **Bước 2 (Turn):** Xoay mũi máy bay hướng thẳng về tọa độ Home ($\psi_{\text{sp}} = \text{atan2}(\Delta E, \Delta N)$).
  - **Bước 3 (Return):** Bay thẳng về Home với vận tốc hành trình $4.0\text{ m/s}$.
  - **Bước 4 (Descend):** Khi vào bán kính $1.5\text{m}$ quanh Home, hạ cánh từ từ với vận tốc $-0.6\text{ m/s}$.
  - **Bước 5 (Auto-Disarm):** Bộ phát hiện tiếp đất (Land Detector) xác nhận chạm đất $\rightarrow$ Ngắt động cơ sau 1.0s.
- [ ] **Bộ phát hiện tiếp đất chống áp suất giả (Land Detector with Ground Effect Rejection):**
  - Khóa nhánh bù áp suất dương của Barometer khi hạ cánh.
  - Nhận diện chạm đất bằng 3 điều kiện: Ga ở sàn 5%, vận tốc $|v_z| < 0.2\text{m/s}$, gia tốc $a_z$ ổn định.
- [ ] **Kích hoạt Failsafe tự động:**
  - Mất sóng RC quá $1.5\text{s}$ hoặc điện áp pin tụt dưới ngưỡng $10.5\text{V}$ (LiPo 3S) $\rightarrow$ Tự động chuyển sang chế độ RTL.

---

### 📌 MỤC 3: Trình Hướng Dẫn Hiệu Chuẩn Cảm Biến Trên GCS (Calibration Wizard)
- [ ] **Wizard La Bàn 3D (Compass 360° Sphere Fitting):**
  - GCS thu thập vector từ trường 3D từ cổng Telemetry, vẽ đám mây điểm quả cầu 3D xoay thời gian thực.
  - Thuật toán Hồi quy cầu Kasa $4 \times 4$ tính toán chính xác sai số sắt cứng (Hard-Iron Offsets: $X_{\text{off}}, Y_{\text{off}}, Z_{\text{off}}$) trong $< 1\text{ms}$.
  - Gửi lệnh CLI `param_set CAL_MAG0_XOFF <val>` ghi thẳng vào chip FRAM FM25V02A (Sector 2).
- [ ] **Wizard Cảm Biến Gia Tốc (Accelerometer 6-Point Calibration):**
  - Hướng dẫn úp/ngửa/nghiêng 6 mặt bo mạch Pixhawk (Nose Down, Tail Down, Left, Right, Flat Up, Flat Down).
  - Bù sai số $1g$ trọng trường Trái Đất, lưu giá trị Calib vào FRAM.
- [ ] **Wizard Tay Điều Khiển RC (Transmitter Calibration):**
  - Đo dải xung thực tế của tay cầm RadioMaster Pocket (1000µs - 1500µs - 2000µs).
  - Cấu hình vùng chết (Deadband) và hướng đảo kênh (Reverse).

---

### 📌 MỤC 4: Quy Trình Thẩm Định Bàn Nâng & Chuẩn Bị Bay Thực Tế (Bench Test & Maiden Flight)
- [ ] **Kiểm tra an toàn tháo cánh quạt (Prop-off Motor Test):**
  - Sử dụng Tab 2 (`MOT`) trên Aero-Rust GCS kích hoạt từng động cơ $5\%$ ga.
  - Xác nhận thứ tự Quad-X: $M_1$ (Front-Right, CCW), $M_2$ (Rear-Left, CCW), $M_3$ (Front-Left, CW), $M_4$ (Rear-Right, CW).
- [ ] **Thử nghiệm phản ứng bù góc động học (Dynamic Attitude Compensation Test):**
  - Cầm máy bay trên tay, Arm ở mức ga nhàn rỗi (Idle).
  - Nghiêng máy bay về phía trước $\rightarrow$ Xác nhận 2 motor trước ($M_1, M_3$) tự động tăng ga đẩy lên.
  - Nghiêng máy bay sang phải $\rightarrow$ Xác nhận 2 motor phải ($M_1, M_4$) tự động tăng ga đẩy thăng bằng lại.
- [ ] **Thử nghiệm cắt khẩn cấp Failsafe:**
  - Tắt công tắc RC hoặc gạt cần Kill Switch $\rightarrow$ Cắt toàn bộ xung PWM về $900\mu s$ trong vòng $< 1\text{ms}$.
- [ ] **Chuyến bay thử nghiệm đầu tiên (Maiden Flight):**
  - Bay treo thử nghiệm (Hover) ở độ cao $1\text{m}$ trong chế độ `ALT_HOLD` (30 giây).
  - Tải log MicroSD bằng tiện ích `download_log.py` và chạy FFT phân tích quang phổ rung động.

---

## 4. Kế Hoạch Đóng Gói & Nghiệm Thu Từng Cột Mốc

| Cột mốc | Tệp mã nguồn bàn giao | Bộ kiểm thử đối kháng | Tiêu chuẩn nghiệm thu |
|:---|:---|:---|:---|
| **Cột mốc 1** | `src/control/position/position_control.h/.c` | `tests/test_position_controller.py` | 5/5 ca test PASS, FPU $< 250$ cycles, lệnh CLI `pos_ctrl_test` |
| **Cột mốc 2** | `src/control/navigation/rtl_navigator.h/.c` | `tests/test_rtl_navigator.py` | Máy trạng thái RTL 5 bước, Land detector không báo giả |
| **Cột mốc 3** | `gcs/src/ui/calib_wizard.rs` | `tests/test_mag_calib_kasa.py` | Hồi quy cầu sai số $< 10^{-4}$ Gauss, lưu trực tiếp FRAM |
| **Cột mốc 4** | `docs/MAIDEN_FLIGHT_CHECKLIST.md` | Bench Test Logs & Blackbox FFT | Hoàn thành chuyến bay treo Hovering đầu tiên an toàn 100% |
