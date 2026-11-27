# LỘ TRÌNH KỸ THUẬT TẦNG 4: BỘ ĐIỀU KHIỂN BAY ĐA TẦNG & MA TRẬN ĐỘNG CƠ
**(Cascaded PID Flight Control Stack & Airframe Mixer Subsystem)**

> **Tham chiếu chuẩn kiến trúc hàng không:**
> - PX4 Autopilot: `mc_att_control` (Multicopter Attitude Controller) & `mc_rate_control` (Multicopter Rate Controller)
> - ArduPilot: `AC_AttitudeControl` (Square Root Controller & Feed-Forward PID)
> - Tần số điều khiển vòng lặp:
>   - **Vòng lặp trong (Inner Loop - Rate PID @ 400Hz - 1000Hz):** Trực tiếp tính toán mô-men quay $[L, M, N]$ (Roll, Pitch, Yaw Torques).
>   - **Vòng lặp ngoài (Outer Loop - Angle PID @ 100Hz - 250Hz):** Tính toán vận tốc góc mục tiêu $\mathbf{\omega}_{\text{sp}} = [p_{\text{sp}}, q_{\text{sp}}, r_{\text{sp}}]$.
>   - **Ma trận trộn động cơ (Mixer Subsystem):** Ánh xạ mô-men $[L, M, N]$ và Lực nâng $T$ (Throttle) ra 4 động cơ Quad-X (AUX 1-4 hoặc MAIN 1-4).

---

## 1. Kiến Trúc Bộ Điều Khiển Phân Tầng (Cascaded Architecture)

```mermaid
flowchart LR
    RC["Lệnh điều khiển RC / GCS (Roll, Pitch, Yaw, Throttle)"] --> Outer["Vòng Ngoài: Angle P Controller (@ 250Hz)"]
    AHRS["Trạng thái Tầng 3 (Quaternion, Euler, Rates)"] --> Outer
    Outer -->|"Tốc độ góc mục tiêu (p_sp, q_sp, r_sp)"| Inner["Vòng Trong: Rate PID + FeedForward (@ 1000Hz)"]
    AHRS --> Inner
    Inner -->|"Mô-men yêu cầu (Roll, Pitch, Yaw Torque)"| Mixer["Bộ Trộn Quad-X Mixer (Dynamic Saturation)"]
    Mixer --> Actuators["Xuất xung Direct PWM Timer AUX 1-4 (1000µs - 2000µs)"]
```

---

## 2. Phân Định Quy Chuẩn An Toàn: Bench Test vs Real Flight Test

| Hạng mục | Kiểm thử trên bàn (Bench Test - Tháo cánh quạt) | Khi nào cần bay thực tế (Real Flight)? |
|---|---|---|
| **Mục 1: PID Core** | ✅ **100% Test trên bàn:** Mô phỏng Python + Benchmark chu kỳ DWT FPU trên STM32. | ❌ Không cần bay. |
| **Mục 2: Rate PID** | ✅ **Test trên bàn:** Tháo cánh, xoay tay kiểm tra chiều bù mô-men góc. | 🚁 **Bay Acro/FPV:** Kiểm tra rung giật tần số dao động cánh quạt & cân chỉnh $K_p, K_d$. |
| **Mục 3: Angle PID** | ✅ **Test trên bàn:** Cầm tay nghiêng khung $30^\circ$, đo xung PWM bù góc. | 🚁 **Bay Stabilize:** Kiểm tra độ phẳng tự cân bằng khi buông cần lái giữa trời. |
| **Mục 4: Quad-X Mixer**| ✅ **Test trên bàn:** Đẩy kịch ga 100% + bẻ lái, đo Dynamic Desaturation hạ ga tự động. | 🚁 **Bay thử:** Bay ngoặt gấp ở tốc độ cao ngoài trời. |
| **Mục 5: Alt-Hold PID**| ✅ **Test trên bàn:** Nhấc bo mạch lên 1m đo phản hồi bù ga tự động. | 🚁 **Bắt buộc bay:** Thả cần ga ở giữa, máy bay tự lơ lửng Hovering ổn định. |

---

## 3. Các Mục Lớn Triển Khai Trong Tầng 4

### 📌 MỤC 1: Cấu Trúc Dữ Liệu Bộ Điều Khiển & Thuật Toán PID Chuẩn PX4
- [x] **PID Nâng Cao Chống Bão Hòa Tích Phân (Anti-Windup):**
  - Kẹp tích phân có điều kiện (Conditional Integration / Clamping): Ngừng tích phân khi đầu ra bộ điều khiển đã đạt 100% bão hòa cùng dấu với sai số.
  - Tách nhánh vi phân trên phản hồi (Derivative on Measurement): Tính vi phân dựa trên vận tốc góc thực đo từ Gyro ($-\frac{d\omega}{dt}$) thay vì vi phân sai số ($-\frac{d(e)}{dt}$) để triệt tiêu hiện tượng vọt lố (Setpoint Kick) khi người dùng gạt nhanh cần lái RC.
- [x] **Thành phần dẫn đầu (Feed-Forward Term $K_{\text{ff}}$):**
  - Tăng độ nhạy bám cần lái acro/FPV không có độ trễ pha.
- [x] **Bộ lọc thông thấp cho nhánh vi phân D (D-term Lowpass Filter PT1):**
  - Cắt bỏ nhiễu cao tần từ cánh quạt, chống nóng động cơ và rít motor (suy hao $> 5.8\text{x}$ tại 250Hz).
- [x] **Kiểm chứng thực nghiệm & Đo kiểm:** 5 ca test đối kháng `tests/test_pid_controller.py` PASS 100%. Lệnh CLI `pid_test` tích hợp hoàn tất.

### 📌 MỤC 2: Bộ Điều Khiển Vận Tốc Góc Vòng Trong (Rate Controller @ 1000Hz)
- [x] Chạy đồng bộ trực tiếp với ngắt con quay hồi chuyển MPU-6000 (@ 1000Hz) trong `FastSensorThread` (`src/control/attitude/rate_control.h/.c`).
- [x] Đầu vào: Vận tốc góc thực tế $\mathbf{\omega} = [p, q, r]$ (rad/s) và mục tiêu $\mathbf{\omega}_{\text{sp}}$.
- [x] Đầu ra: Vector mô-men điều khiển chuẩn hóa $\mathbf{u}_{\text{torque}} = [u_{\text{roll}}, u_{\text{pitch}}, u_{\text{yaw}}] \in [-1.0, +1.0]$.
- [x] Tách biệt đặc tính khí động học (Aerodynamic Separation):
  - Roll/Pitch: $K_p = 0.20, K_i = 0.80, K_d = 0.003, D_{\text{lp}} = 30\text{Hz}$ (đáp ứng $T_r \approx 65\text{ms}$, overshoot $< 4.5\%$).
  - Yaw: $K_p = 0.30, K_i = 0.80, K_d = 0.0$ (triệt tiêu rung rít tần số cao do quán tính xoay lớn).
- [x] Cơ chế Ground Handling & AirMode freeze: Cưỡng bức bộ tích phân về 0 khi ở mặt đất (`in_air == false`) chống lật xe khi cất cánh.
- [x] Kiểm chứng thực nghiệm & Đo kiểm: 5 ca test đối kháng `tests/test_rate_controller.py` PASS 100%. Lệnh CLI `rate_test` tích hợp hoàn tất, đo đạt ~180 chu kỳ FPU (~0.11% CPU).

### 📌 MỤC 3: Bộ Điều Khiển Góc Nghiêng Vòng Ngoài (Angle / Attitude Controller @ 250Hz)
- [x] Tính toán sai số tư thế qua Quaternion để triệt tiêu hiện tượng Gimbal Lock khi góc nghiêng lớn (`src/control/attitude/attitude_control.h/.c`):
  $$\mathbf{q}_{\text{err}} = \mathbf{q}^{-1} \otimes \mathbf{q}_{\text{sp}}$$
- [x] Áp dụng quy tắc đường đi ngắn nhất (Shortest Path Convention: $q_{\text{err}, w} \ge 0$) chống quay ngược vòng $360^\circ$ khi vượt biên $\pm 180^\circ$.
- [x] Phép chiếu sai số sang vận tốc góc mục tiêu theo hàm căn bậc hai (Square Root Controller) chuẩn PX4/ArduPilot:
  - Khi sai số nhỏ ($|e| \le e_{\text{thresh}}$): Tuyến tính $\omega_{\text{sp}} = P \cdot e$.
  - Khi sai số lớn ($|e| > e_{\text{thresh}}$): Bám theo đường cong giảm tốc parabol $\sqrt{2 \cdot a_{\text{max}} \cdot |e| - a_{\max} \cdot e_{\text{thresh}}}$ bảo toàn gia tốc quán tính.
- [x] Khóa góc nghiêng tối đa (Tilt Angle Clamping $\le 45^\circ$) bảo toàn tỷ lệ hướng vector Roll/Pitch.
- [x] Kiểm chứng thực nghiệm: 5 ca test đối kháng `tests/test_attitude_controller.py` PASS 100%, mô phỏng kín 2 tầng hội tụ sai số $0.012^\circ$, overshoot $0.00^\circ$. Lệnh CLI `att_ctrl_test` tích hợp hoàn tất.

### 📌 MỤC 4: Ma Trận Động Cơ Đa Cánh Quad-X & Thuật Toán Phân Bổ Lực (Airframe Mixer)
- [x] Cấu hình chuẩn Quad-X (PX4 / Betaflight standard) (`src/control/mixer/mixer.h/.c`):
  - Motor 1 (Front Right - CCW): $T - \text{Roll} + \text{Pitch} + \text{Yaw}$
  - Motor 2 (Rear Left - CCW): $T + \text{Roll} - \text{Pitch} + \text{Yaw}$
  - Motor 3 (Front Left - CW): $T + \text{Roll} + \text{Pitch} - \text{Yaw}$
  - Motor 4 (Rear Right - CW): $T - \text{Roll} - \text{Pitch} - \text{Yaw}$
- [x] **Thuật toán Dynamic Desaturation (Bảo toàn điều khiển góc khi bão hòa ga):**
  - Khi Throttle cao (ví dụ 100%) mà phi công bẻ lái gấp $\to$ Tự động hạ Throttle tổng thể xuống để nhường toàn bộ biên độ công suất cho Roll/Pitch, bảo toàn 100% lực điều khiển góc.
  - Khi Throttle quá thấp (AirMode / Idle 5%): Tự động nâng Throttle sàn để giữ nguyên khả năng kiểm soát tư thế kể cả khi thả hết ga.
  - Phân tầng ưu tiên Yaw: Khi bão hòa 2 đầu, tự động giảm biên độ xoay Yaw để bảo vệ tuyệt đối 2 trục thăng bằng Roll và Pitch.
- [x] Ánh xạ xung PWM phần cứng: $900\mu\text{s}$ khi Disarmed, $1080\mu\text{s}$ khi Armed Idle, $2000\mu\text{s}$ khi Full Throttle (`M1/M2 CW, M3/M4 CCW` đồng bộ sơ đồ tab `MOT`).
- [x] Kiểm chứng thực nghiệm: 5 ca test đối kháng `tests/test_quad_mixer.py` PASS 100%. Lệnh CLI `mixer_test` tích hợp hoàn tất.

### 📌 MỤC 5: Bộ Điều Khiển Độ Cao Vòng Ngoài (Altitude Hold PID Controller @ 50Hz)
- [x] Dung hợp độ cao $h$ và vận tốc leo $v_{\text{climb}}$ từ Tầng 3 (Mục 5) (`src/control/altitude/alt_control.h/.c`).
- [x] Cần gạt Throttle ở giữa ($\pm 10\%$ deadband) $\to$ Máy bay tự động giữ độ cao tĩnh (Alt-Hold).
- [x] Đẩy cần lên $\to$ Leo đều với tốc độ tỷ lệ thuận ($v_{\text{climb, sp}} \le +2.5\text{m/s}$), kéo xuống kẹp giới hạn an toàn chống Vortex Ring State ($\ge -1.5\text{m/s}$).
- [x] Thuật toán bù góc nghiêng khí động học: $T_{\text{eff}} = T / \max(\cos\theta, \cos 45^\circ)$.
- [x] Đầu ra: Bù ga tự động (Hover Throttle Feedforward + PID) cộng vào ma trận Mixer.
- [x] Kiểm chứng thực nghiệm: 5 ca test đối kháng `tests/test_alt_hold_controller.py` PASS 100%. Lệnh CLI `alt_ctrl_test` tích hợp hoàn tất, đo đạt 200 chu kỳ FPU (~0.0059% CPU @ 50Hz). Hoàn tất 100% Cột mốc 5.
