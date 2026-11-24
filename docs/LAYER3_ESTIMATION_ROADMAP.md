# LỘ TRÌNH QUY HOẠCH CHI TIẾT TẦNG 3: STATE ESTIMATION & SENSOR FUSION
> **Dự án:** Flight-Controller (Pixhawk 2.4.8 STM32F427VIT6 Cortex-M4F 168MHz + ChibiOS RTOS)  
> **Mục tiêu:** Ước lượng vector trạng thái động học UAV $\mathbf{x}(t)$ thời gian thực: chuẩn xác, không trễ pha, ổn định số học, chịu lỗi cảm biến và kiểm chứng đo đạc thực tế.

---

## 🏛️ 1. PHÂN TÍCH KIẾN TRÚC: MAHONY AHRS & INERTIAL NAV SO SÁNH VỚI PX4

### 1.1. So sánh với Ngăn xếp PX4 Autopilot
Trong ngăn xếp PX4:
- Khi **không có GNSS**, PX4 chính thức khuyến nghị sử dụng mô đun `attitude_estimator_q` (bộ lọc bổ sung Quaternion $\text{SO}(3)$ tương tự Mahony) vì tính ổn định cao, không phụ thuộc vị trí và tải tính toán nhẹ.
- Khi **có GNSS**, PX4 sử dụng `ekf2` (fuse scalar updates, tích phân delta-angle/velocity 200Hz, update EKF 100Hz).
- **Lựa chọn cho dự án này:** 
  - Ước lượng tư thế: **Mahony AHRS $\text{SO}(3)$** (kế thừa các tinh hoa từ `attitude_estimator_q`).
  - Ước lượng độ cao: **Bộ lọc quán tính bổ sung bậc 3** (kế thừa từ `AP_InertialNav` / PX4 Altitude estimator).
  - Ước lượng vị trí ngang: **Bộ lọc quán tính bổ sung 6 trạng thái** dung hợp trực tiếp vận tốc Doppler và vị trí GPS qua bộ đệm trễ Ring Buffer.
  - Phân tầng độc lập (Modular Decoupling): Lỗi GPS hay Baro **không bao giờ ảnh hưởng đến góc Roll/Pitch**, bảo đảm máy bay luôn giữ vững thăng bằng.

### 1.2. Phân tách Hai Đường Dữ liệu Cảm biến (Data Path Separation)
Khớp với kiến trúc module `sensors` của PX4, firmware phân tách rõ 2 luồng dữ liệu độc lập từ MPU-6000:
1. **Đường điều khiển Rate PID (Rate Controller Path - Ưu tiên trễ tối thiểu):**
   - Lấy dữ liệu Gyro ở tần số 1000 Hz.
   - Đi qua DLPF phần cứng 188Hz ($1.9\text{ms}$) $\rightarrow$ Notch filter $150-200\text{Hz}$ ($\approx 0.5\text{ms}$) $\rightarrow$ PT1 $90\text{Hz}$ ($\approx 1.7\text{ms}$).
   - **Tổng trễ chuỗi lọc:** $\le 4.1\text{ms}$.
   - **Động cơ xuất qua AUX OUT 1-6:** Chạy trực tiếp qua Timer TIM1/TIM4 của STM32F427 với độ trễ ghi thanh ghi $\approx 6\text{ns}$ (không đi qua chip phụ PX4IO trễ $5.4\text{ms}$ như chân MAIN).
2. **Đường ước lượng trạng thái (Estimator Path - Ưu tiên độ sạch và không méo pha):**
   - **AHRS:** Sử dụng dữ liệu Gyro thô (hoặc chỉ qua DLPF phần cứng) tích lũy góc $\Delta\theta$ (Coning compensation), **không lấy Gyro sau chuỗi lọc PT1/Notch** để tránh trễ pha và méo dạng tích phân.
   - **Gia tốc kế Accel cho AHRS & Độ cao:** Lọc qua bộ lọc bậc 2 Butterworth Transposed Direct Form II ở tần số $30\text{Hz}$ để triệt tiêu hoàn toàn sóng rung chấn $150-200\text{Hz}$, chống lỗi chỉnh lưu SRE.

---

## 🧭 2. QUY ƯỚC HỆ TỌA ĐỘ DUY NHẤT (UNIFIED COORDINATE FRAMES)

Toàn bộ dự án tuân thủ nghiêm ngặt **chuẩn hàng không NED / FRD**:

```
           X_body (Front)
                 ▲
                 │
                 │
    Y_body ◄─────┘
   (Right)       \
                  \
                   ▼ Z_body (Down)
```

1. **Hệ tọa độ quán tính Trái Đất (Navigation Frame):** **NED (North - East - Down)**
   - Trục $X_n$: Hướng Bắc địa lý (True North).
   - Trục $Y_n$: Hướng Đông (East).
   - Trục $Z_n$: Hướng thẳng xuống tâm Trái Đất (Down).
   - **Gia tốc trọng trường:** $\mathbf{g}_n = [0, 0, +g]^T$ với $g = 9.80665\text{ m/s}^2$.
2. **Hệ tọa độ thân máy bay (Body Frame):** **FRD (Front - Right - Down)**
   - Trục $X_b$: Hướng về mũi máy bay (Forward).
   - Trục $Y_b$: Hướng sang cánh phải (Right).
   - Trục $Z_b$: Hướng thẳng xuống đáy bụng máy bay (Down).
3. **Quy ước cảm biến đo Specific Force (Lực riêng $\mathbf{f}_b$):**
   - Cảm biến gia tốc kế MEMS đo phản lực bề mặt: $\mathbf{a}_{\text{measured}} = \mathbf{f}_b = \mathbf{a}_{\text{kinematic}} - \mathbf{R}^T \mathbf{g}_n$.
   - **Trạng thái nằm yên thăng bằng trên bàn:**
     - Gia tốc kế đọc: $\mathbf{a}_{\text{measured}} = [0, 0, -g]^T \approx [0, 0, -9.81\text{ m/s}^2]$ (Trục Z đo âm do phản lực nâng từ mặt bàn).
     - Vector ước lượng hướng lên (ngược trọng lực) theo hệ thân: $\mathbf{v}_{\text{up}} = -\mathbf{R}^T [0, 0, 1]^T = [-R_{31}, -R_{32}, -R_{33}]^T$ (hướng về $-Z_b$).
   - **Khử trọng lực trong hệ NED:**
     $$\mathbf{a}_n = \mathbf{R}(\mathbf{q}) \cdot \mathbf{a}_{\text{body}} + \begin{bmatrix} 0 \\ 0 \\ g \end{bmatrix}$$
     Khi nằm yên: $\mathbf{R} \cdot [0, 0, -g]^T + [0, 0, g]^T = [0, 0, 0]^T$ (Gia tốc thẳng đứng bằng đúng 0).

---

## ⚠️ 3. BẢNG PHÒNG VỆ CÁC BẪY VẬT LÝ ĐỘNG HỌC

| STT | Hiện tượng vật lý | Hậu quả thực tế | Giải pháp kỹ thuật chuẩn mực (PX4-Grade) |
|---|---|---|---|
| **1** | **Cua đồng điều phối (Coordinated Turn)** | Khi cua nghiêng $\theta$, lực nâng $1/\cos\theta \cdot g$ hướng dọc trục thân khiến gia tốc kế tưởng nhầm máy bay đang bằng phẳng. Nếu cổng rộng ($\delta_{\text{max}} = 0.35g$), ở góc $30^\circ$ Mahony vẫn tin Accel $80\%$, kéo sụp góc roll ước lượng chỉ trong $2.5\text{s}$. | **Thu hẹp cổng gia tốc & Cổng con quay:**<br>- Thu hẹp $\delta_{\text{max}} = 0.12g$ (dải $0.88g - 1.12g$).<br>- Hệ số suy giảm theo con quay: $w_{\omega} = \frac{1}{1 + (\|\mathbf{\omega}\| / \omega_{\text{th}})^2}$ ($\omega_{\text{th}} = 50^\circ/\text{s}$).<br>- Trọng số tổng hợp: $w_a = w_{\text{norm}} \cdot w_{\omega}$.<br>- Khi có GPS: Trừ gia tốc hướng tâm $\mathbf{a}_{\text{centripetal}} = \mathbf{\omega} \times \mathbf{v}_{\text{body}}$ (với $\mathbf{v}_{\text{body}} = \mathbf{R}^T \mathbf{v}_{\text{NED}}$). |
| **2** | **Nhiễu từ trường làm méo góc Roll/Pitch** | Nếu dùng tích có hướng 3D đầy đủ $\mathbf{m} \times \mathbf{w}$, dị thường từ hoặc dòng động cơ sẽ làm lệch cả góc cân bằng Roll và Pitch của máy bay. | **Chiếu sai số từ trường lên trục đứng thân máy (Heading-Only Correction):**<br>- Sai số góc Yaw: $e_{\text{yaw}} = (\mathbf{m}_{\text{norm}} \times \mathbf{w}) \cdot \mathbf{v}_{\text{up}}$.<br>- Vector sai số chiếu: $\mathbf{e}_m = e_{\text{yaw}} \cdot \mathbf{v}_{\text{up}}$.<br>- Tích lũy vector bias 3D: $\mathbf{b}_{\text{gyro}} \leftarrow \mathbf{b}_{\text{gyro}} + K_{i, \text{yaw}} \cdot \mathbf{e}_m \cdot \Delta t$. |
| **3** | **Độ trễ pha cảm biến GPS ($100\text{ms} - 120\text{ms}$)** | Dữ liệu vị trí/vận tốc từ GPS phản ánh trạng thái của quá khứ. Nếu trừ trực tiếp vào trạng thái hiện tại sẽ làm dao động điều khiển vị trí. | **Ring Buffer đồng bộ trễ quán tính (Delayed Observation Matching):**<br>- Lưu vector trạng thái quán tính vào Ring Buffer (độ dài 250ms @ 50Hz).<br>- Timestamp nhận byte cuối trừ trễ truyền thông đã đo ($\approx 120\text{ms}$), tua ngược Ring Buffer để tính innovation. |
| **4** | **Hiệu ứng mặt đất (Ground Effect) & Gió quẩn** | Khi hạ cánh cách đất $< 0.5\text{m}$, luồng gió cánh quạt đập đất dội ngược tạo áp suất cao giả tạo $\rightarrow$ Baro báo drone "tụt sâu", FC tự bơm ga làm nảy tưng tưng. | **Vùng chết một chiều (One-sided Deadzone) & Máy trạng thái tiếp đất:**<br>- Điều kiện vào `LANDING_DESCENT`: Vận tốc đi xuống $v_z > 0.3\text{m/s}$, vận tốc ngang $v_{xy} < 0.5\text{m/s}$, độ cao ước lượng $z < 1.0\text{m}$, Throttle $< 30\%$.<br>- Khi cờ tiếp đất tích cực: Áp dụng vùng chết một chiều (One-sided deadzone) bỏ qua các innovation âm của Baro (áp suất cao giả tạo), giữ nguyên khả năng nhận biết khi rơi thật. |
| **5** | **Rung chấn vượt ngưỡng (Clipping & SRE)** | Rung cơ học bão hòa $\pm 16g$ cắt đỉnh sóng sin, sinh sai số chỉnh lưu (Sensor Rectification Error) tạo gia tốc ảo hút drone bay vọt lên trời. | **Giám sát Clipping & Tăng độ tin cậy Baro:**<br>- Đếm số mẫu bão hòa $|\text{raw}| \ge 32760$. Nếu vượt $> 10\text{ mẫu/s}$: cảnh báo rung đỏ.<br>- **Tăng tần số tự nhiên $\omega_0$ của bộ lọc độ cao** (từ $1.5\text{ rad/s} \rightarrow 3.0\text{ rad/s}$) để tăng trọng số hiệu chỉnh của Baro, bớt phụ thuộc vào gia tốc kế đang bị nhiễu. |

---

## 🧭 4. BỐN CỘT MỐC BAY THỬ NGHIỆM (FLYABLE MILESTONES) VÀ FAILSAFE

```
┌────────────────────────────────────────────────────────────────────────┐
│ CỘT MỐC 1: BAY CHẾ ĐỘ ACRO / RATE (Thủ công FPV)                        │
│ • Hoàn thành:                                                          │
│   - Mục 1: Toán Quaternion, Fast Math (FPU hardware VSQRT).           │
│   - Mục 2: Chuỗi lọc Gyro trễ thấp (< 4.2ms) xuất PWM qua AUX 1-6.    │
│   - Mục 7: High-rate Blackbox Logging (Gyro thô & lọc @ 1000Hz).       │
│   - Hiệu chuẩn: Bias tĩnh Gyro 1000 mẫu khi boot.                     │
│   - Safety: Failsafe mất sóng RC (Kill Switch), Watchdog mất ngắt IMU. │
│   *Lưu ý: Không ngắt động cơ khi nghiêng > 60° ở chế độ Acro!         │
│ • Kiểm chứng: Cầm bo lắc trên tay, đồ thị Rate p, q, r trên GCS phản   │
│   xạ tức thì, trễ pha < 4.2ms, không có răng cưa rung chấn.            │
└────────────────────────────────────────────────────────────────────────┘
                                 │
                                 ▼
┌────────────────────────────────────────────────────────────────────────┐
│ CỘT MỐC 2: BAY CHẾ ĐỘ ANGLE / STABILIZE (Tự giữ thăng bằng)            │
│ • Hoàn thành:                                                          │
│   - Mục 3: Mahony AHRS đồng bộ IMU @ 1000Hz, Soft Accel Gate + |ω|,    │
│     cổng khóa học bias con quay (|ω| < 10°/s), khôi phục khi số hỏng.  │
│   - Mục 4: Khởi tạo tư thế qua DCM trực tiếp, La bàn ngoài trên cột cắm,│
│     chỉ sửa Yaw, bù từ thiên WMM, bù dòng CompassMot.                  │
│   - Hiệu chuẩn: Accel 6 hướng và La bàn 3D Ellipsoid Fit.             │
│   - Safety: Ngắt động cơ góc lật > 60° (debounce 500ms, kiểm tra rung),│
│     Phát hiện dị thường từ trường (Mag Anomaly Rejection).            │
│ • Kiểm chứng: PFD Horizon trên GCS nghiêng chuẩn 1:1 theo bo mạch;     │
│   Replay log SITL cua đồng điều không bị tụt góc chân trời.            │
└────────────────────────────────────────────────────────────────────────┘
                                 │
                                 ▼
┌────────────────────────────────────────────────────────────────────────┐
│ CỘT MỐC 3: BAY CHẾ ĐỘ ALTITUDE HOLD (Giữ độ cao tự động)               │
│ • Hoàn thành:                                                          │
│   - Mục 5: Khử trọng lực NED, Bộ lọc quán tính bổ sung 3-State         │
│     (gain chuẩn hóa nhân Δt_baro), vùng chết Ground Effect.            │
│   - Failsafe: Mất Baro tự động chuyển về chế độ Angle cảnh báo pilot. │
│ • Kiểm chứng: Nâng hạ FC bằng tay, độ cao z và vz bám mượt mà,         │
│   sai số tĩnh < 0.15m, tiếp đất không bị nảy tưng.                     │
└────────────────────────────────────────────────────────────────────────┘
                                 │
                                 ▼
┌────────────────────────────────────────────────────────────────────────┐
│ CỘT MỐC 4: BAY CHẾ ĐỘ POSITION HOLD (Treo định vị ngoài trời)          │
│ • Hoàn thành:                                                          │
│   - Mục 6: Đổi tọa độ Lat/Lon (int32) sang NED phẳng mét,              │
│     bộ lọc quán tính ngang 6 trạng thái (dung hợp vận tốc Doppler),   │
│     đệm trễ Ring Buffer GPS, reset innovation khi lệch > 2s.           │
│   - Failsafe: Mất GPS (hAcc > 2.5m, sAcc > 0.5m/s) -> Chuyển ngay sang │
│     Alt-Hold hoặc Descend, TUYỆT ĐỐI KHÔNG tự tiện kích hoạt RTH!      │
│ • Kiểm chứng: Drone tự treo ổn định trong vùng bán kính < 1.0m ngoài trời.│
└────────────────────────────────────────────────────────────────────────┘
```

---

## 📦 5. BẢN ĐỒ CHI TIẾT 7 MỤC LỚN TRIỂN KHAI

### MỤC LỚN 1: TOÁN HỌC & CƠ SỞ ĐẠI SỐ (`firmware/src/math/`)

#### 1.1. Thư viện Quaternion 4 chiều (`quaternion.h/.c`)
- [x] **Định nghĩa kiểu dữ liệu:** Struct `quaternion_t` gồm $[q_0, q_1, q_2, q_3]^T$ (chuẩn Hamilton với scalar $q_0$).
- [x] **Tối ưu hóa phép quay:**
  - Phép nhân Quaternion: $\mathbf{q}_a \otimes \mathbf{q}_b$.
  - Chuẩn hóa: $\mathbf{q} \leftarrow \mathbf{q} \cdot (1/\sqrt{\mathbf{q}^T \mathbf{q}})$.
- [x] **Chuyển đổi Quaternion $\leftrightarrow$ Góc Euler (NED/FRD):**
  - $\phi = \text{atan2}(2(q_0 q_1 + q_2 q_3), 1 - 2(q_1^2 + q_2^2))$.
  - $\theta = \text{asin}(\text{clamp}(2(q_0 q_2 - q_3 q_1), -1.0f, 1.0f))$.
  - $\psi = \text{atan2}(2(q_0 q_3 + q_1 q_2), 1 - 2(q_2^2 + q_3^2))$.
- [x] **Ma trận quay DCM (Direction Cosine Matrix) chuyển Body sang NED:**
  $$\mathbf{R}(\mathbf{q}) = \begin{bmatrix}
  1 - 2(q_2^2 + q_3^2) & 2(q_1 q_2 - q_0 q_3) & 2(q_1 q_3 + q_0 q_2) \\
  2(q_1 q_2 + q_0 q_3) & 1 - 2(q_1^2 + q_3^2) & 2(q_2 q_3 - q_0 q_1) \\
  2(q_1 q_3 - q_0 q_2) & 2(q_2 q_3 + q_0 q_1) & 1 - 2(q_1^2 + q_2^2)
  \end{bmatrix}$$
- [x] **Cơ chế phòng vệ số học (Quaternion Sanity & Recovery):**
  - Kiểm tra tính hợp lệ số học: nếu phát hiện $\text{isnan}(\mathbf{q})$ hoặc $\|\mathbf{q}\| < 10^{-4}$:
    - Khôi phục lại trạng thái quaternion hợp lệ gần nhất (`last_valid_q`).
    - Xóa vector bias con quay về $0$.
    - Bật cờ cảnh báo `ESTIMATOR_NUMERICAL_RECOVERY`.

#### 1.2. Thư viện Số Học Nhanh & Khai thác Phần cứng (`fast_math.h/.c`)
- [x] **Khai thác FPU phần cứng Cortex-M4F:**
  - Bật `-fno-math-errno` trong Makefile để `sqrtf(x)` dịch trực tiếp thành lệnh phần cứng `VSQRT.F32` (14 cycles $= 0.083\mu s$).
- [x] **Fast Atan2:** Xấp xỉ đa thức đạt sai số tuyệt đối $< 0.005^\circ$ (Đạt $0.0047^\circ$ qua đa thức Hastings bậc 7).
- [x] **Bảo vệ ép kiểu:** Bật `-Wdouble-promotion` trong Makefile (kèm ép kiểu `(double)` tường minh trong các lệnh log `printf`).

---

### MỤC LỚN 2: BỘ LỌC TÍN HIỆU CẢM BIẾN TIỀN XỬ LÝ (`firmware/src/filters/`)

#### 2.1. Phân tách hai chuỗi lọc độc lập (Rate vs Estimation)
1. **Chuỗi lọc Gyro cho Rate PID (Tối thiểu hóa trễ pha, mục tiêu trễ $\le 4.1\text{ms}$):**
   - [x] **Phần cứng DLPF MPU-6000:** `CONFIG = 0x01` (DLPF Gyro 188Hz, trễ $1.9\text{ms}$; Accel 188Hz, trễ $2.0\text{ms}$).
   - [x] **Bộ lọc Notch tĩnh/động (`filter_notch.h/.c`):** Triệt tiêu dải rung cánh quạt $150 - 200\text{Hz}$ (trễ $\approx 0.5\text{ms}$).
   - [x] **Bộ lọc PT1 nhẹ (`filter_pt1.h/.c`):** Tần số cắt $90\text{Hz}$ với công thức chuẩn hóa exact -3dB ($\tau \approx 1.7\text{ms}$).
   - [x] *Tổng trễ nhóm Gyro:* $1.9 + 0.5 + 1.77 = 4.17\text{ms} \le 4.2\text{ms}$ (Bỏ qua Biquad ở vòng Rate để bảo toàn pha).
2. **Chuỗi lọc Accel cho AHRS & Độ cao (Triệt tiêu tối đa rung chấn):**
   - [x] DLPF phần cứng 188Hz ($2.0\text{ms}$).
   - [x] Bộ lọc thông thấp bậc 2 Butterworth cấu trúc **Transposed Direct Form II** (`filter_biquad.h/.c`) ở tần số cắt $30\text{Hz}$ gạt sạch rung chấn $180\text{Hz}$ ($> 33\text{dB}$ attenuation), chống lỗi chỉnh lưu SRE.

#### 2.2. Bộ lọc trung vị cho Baro (`filter_median.h/.c`)
- [x] Cửa sổ $N=5$ trượt trên áp suất MS5611 gạt bỏ 100% các xung gai áp suất quẩn gió.
- [x] Bù trễ nhóm 2 mẫu ($40\text{ms}$ tại 50Hz) vào mô hình bộ lọc độ cao.

---

### MỤC LỚN 3: ƯỚC LƯỢNG TƯ THẾ GÓC BAY (MAHONY AHRS - `firmware/src/estimation/ahrs/`)

#### 3.1. Đồng bộ luồng và Quản lý thời gian
- [x] **Kiến trúc luồng:** ISR ngắt EXTI15 DRDY (1000Hz) chỉ ghi nhận timestamp phần cứng `hrt_micros` và phát tín hiệu semaphore giải phóng luồng `FastSensorThread` (ưu tiên `HIGHPRIO`). **Tuyệt đối không chạy toán Mahony trong ISR**.
- [x] **Đồng hồ vi giây phần cứng:** Sử dụng Timer phần cứng 32-bit (`TIM5` @ 1MHz) chống tràn trong 71 phút, có cơ chế kẹp thời gian bất thường ($0.5\text{ms} < \Delta t < 5.0\text{ms}$).
- [x] **Nguồn dữ liệu Gyro cho AHRS:** Tích lũy góc quay $\Delta\theta$ từ Gyro thô (hoặc qua DLPF 188Hz), **không lấy Gyro sau PT1/Notch** để bảo toàn dạng sóng thực.

#### 3.2. Thuật toán Mahony AHRS trên hệ trục NED/FRD (`mahony_ahrs.h/.c`)
1. **Dự báo vector hướng lên lý thuyết (ngược trọng lực):**
   $\mathbf{v}_{\text{up}} = [-R_{31}, -R_{32}, -R_{33}]^T$ (hướng về trục $-Z_b$ trong hệ FRD).
2. **Sai số góc nghiêng từ gia tốc kế:**
   $\mathbf{e}_a = \mathbf{a}_{\text{norm}} \times \mathbf{v}_{\text{up}}$.
3. **Cổng trọng số kép (Soft Accel Gate + Con quay):**
   - $\delta_a = |\|\mathbf{a}\| - g| / g$.
   - $w_{\text{norm}} = \text{clamp}\left(1.0f - \left(\frac{\delta_a}{0.12f}\right)^2, 0.0f, 1.0f\right)$.
   - $w_{\omega} = \frac{1.0f}{1.0f + (\|\mathbf{\omega}\| / 0.87f)^2}$ ($0.87\text{ rad/s} \approx 50^\circ/\text{s}$).
   - $w_a = w_{\text{norm}} \cdot w_{\omega}$.
4. **Hiệu chỉnh PI bù trôi Gyro (Tích hợp cổng khóa học bias $\|\mathbf{\omega}\| < 10^\circ/\text{s}$):**
   - **Cổng học bias nghiêm ngặt:** Chỉ tích lũy bias khi máy bay bay tương đối tĩnh:
     $$\text{Nếu } (w_a > 0.2f) \text{ VÀ } (\|\mathbf{\omega}\| < 0.175\text{ rad/s} \approx 10^\circ/\text{s}):$$
     $$\mathbf{b}_{\text{gyro}} \leftarrow \mathbf{b}_{\text{gyro}} + K_i \cdot \mathbf{e}_a \cdot \Delta t$$
   - Giới hạn tích phân: $\|\mathbf{b}_{\text{gyro}}\| \le \text{BIAS\_MAX}$ ($2.0^\circ/\text{s} \approx 0.035\text{ rad/s}$).
   - Con quay đã hiệu chỉnh:
     $$\mathbf{\omega}_{\text{corr}} = \mathbf{\omega}_{\text{gyro}} + w_a K_p \mathbf{e}_a + \mathbf{b}_{\text{gyro}}$$
5. **Cập nhật Quaternion bậc 1:**
   $$\mathbf{q}_{k} = \mathbf{q}_{k-1} + \frac{1}{2} \mathbf{q}_{k-1} \otimes \begin{bmatrix} 0 \\ \mathbf{\omega}_{\text{corr}} \end{bmatrix} \Delta t$$
   $$\mathbf{q}_{k} \leftarrow \text{normalize}(\mathbf{q}_{k})$$
- [x] **Tham số khởi điểm chuẩn PX4:** $K_p = 0.4f, K_i = 0.02f$.

#### 3.3. Truy xuất an toàn đa luồng (Seqlock / Double-Buffer)
- [x] Triển khai Seqlock 32-bit sequence counter trong struct `ahrs_state_t`.
- [x] **Tích hợp các cờ hợp lệ (Health & Validity Flags):**
  - `converged`, `anomaly_detected`.
  - Độ trôi tích phân, counter update và timestamp DWT.

---

### MỤC LỚN 4: LA BÀN NGOÀI & KHÓA HƯỚNG BAY (COMPASS & HEADING FUSION) - [HOÀN THÀNH 100%]

#### 4.1. Khởi tạo tư thế trực tiếp qua ma trận DCM (Không qua Euler)
- [x] Kiểm tra điều kiện vector cảm biến hợp lệ ($\|\mathbf{a}\|^2 \ge 1.0, \|\mathbf{m}\|^2 \ge 10^{-4}$).
- [x] Xây dựng trực tiếp ma trận xoay TRIAD orthonormal từ vector phản lực gia tốc và từ trường $\mathbf{R} = M_{\text{ref}} M_{\text{obs}}^T = [-\mathbf{w}_3, -\mathbf{w}_2, -\mathbf{w}_1]^T$ trong `mahony_ahrs_init_from_accel_mag`.
- [x] Chuyển ma trận DCM sang Quaternion qua thuật toán Shepperd `quat_from_dcm()`, loại bỏ hoàn toàn điểm kỳ dị Euler và Gimbal Lock. Đã kiểm chứng sai số khởi tạo $0.0000^\circ$ trên nhiều góc lộn nhào.

#### 4.2. Hiệu chuẩn Cảm biến (Calibration Suite)
- [x] **Hiệu chuẩn tĩnh Gyro Bias lúc boot:** Đo bias tĩnh 500 mẫu trong `mpu6000.c`.
- [x] **Bảng tham số FRAM lưu Offset La bàn:** Đã hỗ trợ `CAL_MAG0_XOFF`, `YOFF`, `ZOFF` sẵn sàng nạp từ QGC / Aero-Rust GCS.
- [ ] **Wizard Calib La bàn 6 hướng (Ellipsoid Fit):** Sẽ triển khai công cụ xoay 6 mặt để tự động tính 3 số bù sắt cứng (Hard-iron offset), khắc phục độ lệch tĩnh $\sim 17^\circ$ so với la bàn iPhone/GPS.

#### 4.3. Dung hợp từ trường chỉ sửa góc Yaw & Cập nhật Vector Bias 3D
- [x] Vector tham chiếu chuẩn Bắc - Dưới: $\mathbf{b} = [\sqrt{h_x^2 + h_y^2}, 0, h_z]^T$ (bảo toàn góc dip tự nhiên).
- [x] Vector từ trường dự kiến theo thân máy: $\mathbf{w} = \mathbf{R}^T(\mathbf{q}) \cdot \mathbf{b}$.
- [x] **Sai số góc Yaw và chiếu Heading-Only:**
  $$e_{\text{yaw}} = (\mathbf{m}_{\text{norm}} \times \mathbf{w}) \cdot \mathbf{v}_{\text{up}}$$
  $$\mathbf{e}_m = e_{\text{yaw}} \cdot \mathbf{v}_{\text{up}}$$
  Bảo đảm $\mathbf{e}_m$ luôn song song với $\mathbf{v}_{\text{up}}$, cách ly hoàn toàn Roll và Pitch ($\Delta\text{Roll} = 0.0000^\circ, \Delta\text{Pitch} = 0.0000^\circ$ khi tiêm $+1.5\text{G}$ nhiễu từ).
- [x] **Cơ chế Zero-Order Hold (ZOH):** Lưu giữ vector $\mathbf{e}_m$ và trọng số $w_m$ qua các nhịp IMU 1000Hz giữa hai lần đọc la bàn 10-50Hz, giải quyết dứt điểm hiện tượng suy hao lực kéo do lệch tần số.
- [x] **Mag Anomaly Rejection:** Tự động gạt bỏ $100\%$ ($w_m = 0.0$) khi cường độ $\|\mathbf{m}\|$ lệch $> 35\%$ so với từ trường chuẩn Trái Đất.
- [x] **Dual-Mag Priority & Failover:** Hỗ trợ cấu hình `CAL_MAG_PRIO` (0: Auto Fallback, 1: Force Ext HMC5883L, 2: Force Int IST8310). Chuyển mạch mượt mà khi tháo cáp hoặc gặp dị thường.
- [x] **Nghiệm thu phần cứng Pixhawk 2.4.8:** Khóa cứng góc hướng Yaw tại hướng Bắc ($358^\circ$) và hướng Đông ($090^\circ$), tốc độ trôi tĩnh $0.0^\circ/\text{s}$.
  - So sánh góc nghiêng từ trường (Dip angle): cho phép lệch $\le 20^\circ$.
  - Nếu chưa có GPS: Sử dụng giá trị trung bình định cấu hình trong FRAM.
  - Khi từ thiên thay đổi: Xoay thẳng Quaternion (quaternion correction) để không làm tăng vọt bias con quay.
- [ ] **CompassMot:** Quy trình đo dòng pin $I_{\text{batt}}$ từ $0-100\%$ ga trên giá thử để xác định vector $\mathbf{K}_{\text{mot}}$.

---

### MỤC LỚN 5: ƯỚC LƯỢNG ĐỘ CAO & VẬN TỐC LEO (ALTITUDE ESTIMATION - `firmware/src/estimation/altitude/`)

#### 5.1. Khử trọng lực chuẩn xác theo hệ NED
- [x] Chuyển gia tốc thân máy FRD sang trục Z của hệ NED và khử trọng trường:
  $$a_{z, n} = R_{31} a_x + R_{32} a_y + R_{33} a_z + g$$
  Khi nằm yên: $a_{z, n} = 0$. Gia tốc hướng lên: $a_{\text{up}} = -a_{z, n}$.

#### 5.2. Bộ lọc quán tính bổ sung 3 trạng thái (Gain nhân $\Delta t_{\text{baro}}$ chuẩn xác)
- [x] **Vector trạng thái:** $\mathbf{x} = [z, v_z, a_{\text{bias}}]^T$ ($z$ là độ cao theo trục NED, hướng xuống đất).
- [x] **Dự báo quán tính (Predict @ 1000 Hz):**
  $$a_{\text{corr}} = a_{z, n} - a_{\text{bias}}$$
  $$z_{k} = z_{k-1} + v_{z, k-1} \Delta t + \frac{1}{2} a_{\text{corr}} \Delta t^2$$
  $$v_{z, k} = v_{z, k-1} + a_{\text{corr}} \Delta t$$
- [x] **Hiệu chỉnh theo khí áp kế (Update @ 50 Hz):**
  - Chuyển độ cao Baro sang hệ NED: $z_{\text{baro, NED}} = -(\text{alt}_{\text{baro}} - \text{alt}_{\text{ref}})$.
  - Sai số quan sát: $\tilde{z} = z_{\text{baro, NED}} - z_{k}$.
  - **Cập nhật trạng thái rời rạc (Bắt buộc nhân $\Delta t_{\text{baro}} = 0.02\text{s}$):**
    $$z_{k} \leftarrow z_{k} + (K_1 \cdot \Delta t_{\text{baro}}) \cdot \tilde{z}$$
    $$v_{z, k} \leftarrow v_{z, k} + (K_2 \cdot \Delta t_{\text{baro}}) \cdot \tilde{z}$$
    $$a_{\text{bias}} \leftarrow a_{\text{bias}} - (K_3 \cdot \Delta t_{\text{baro}}) \cdot \tilde{z}$$
  - **Hệ số Gain theo tần số tự nhiên $\omega_0 = 1.5\text{ rad/s}$:**
    $$K_1 = 3\omega_0 = 4.5, \quad K_2 = 3\omega_0^2 = 6.75, \quad K_3 = \omega_0^3 = 3.375$$
- [x] **Kiến trúc Single-Writer an toàn luồng:** Luồng IMU 1000Hz là luồng duy nhất cập nhật trạng thái $z$ và $v_z$, luồng Baro 50Hz chỉ tính sai số và gửi vào hàng đợi `corr_pending`, triệt tiêu hoàn toàn race condition.

#### 5.3. Vùng chết một chiều chống Ground Effect & Máy trạng thái tiếp đất
- [x] **Áp dụng vùng chết một chiều (One-sided deadzone):**
  - Khi $z_{\text{agl}} < 1.0\text{m}$, nếu $\tilde{z} < 0$ (Baro báo tụt sâu hơn do quẩn gió tăng áp suất): kẹp ngưỡng sai số $\tilde{z} = \max(\tilde{z}, -\text{DEADZONE})$.
  - Nếu $\tilde{z} \ge 0$ (Baro báo rơi thật): cập nhật bình thường.
- [x] **Nghiệm thu phần cứng Pixhawk 2.4.8:** Predict chỉ tốn 97 cycles FPU (~577ns, CPU load 0.05%), Seqlock 1000/1000 atomic reads OK, lệnh CLI `alt` và `alt_test` PASS.

---

### MỤC LỚN 6: ƯỚC LƯỢNG VỊ TRÍ & VẬN TỐC NGANG (HORIZONTAL POSITION ESTIMATION)

#### 6.1. Xử lý tọa độ GPS `int32_t` $10^{-7\circ}$ & Vận tốc Doppler
- [x] Giữ nguyên Lat/Lon dạng số nguyên `int32_t`. Khóa Home $\text{Lat}_0, \text{Lon}_0$.
- [x] Quy đổi khoảng cách sang mét phẳng NED:
  $$x_{\text{North}} = (\text{Lat} - \text{Lat}_0) \cdot 10^{-7} \cdot \frac{\pi}{180} \cdot R_{\text{earth}}$$
  $$y_{\text{East}} = (\text{Lon} - \text{Lon}_0) \cdot 10^{-7} \cdot \frac{\pi}{180} \cdot R_{\text{earth}} \cdot \cos(\text{Lat}_0)$$
- [x] Trích xuất trực tiếp vận tốc Doppler Bắc/Đông ($v_{\text{N, gps}}, v_{\text{E, gps}}$) từ gói tin `UBX-NAV-PVT` (chính xác hơn vi phân vị trí rất nhiều).
- [x] **Kiểm tra chất lượng chuẩn PX4:** Yêu cầu `hAcc < 2.5m`, `sAcc < 0.5m/s`, số vệ tinh $\ge 8$ từ `UBX-NAV-PVT` thay cho HDOP thô.

#### 6.2. Bộ lọc quán tính ngang 6 trạng thái & Ring Buffer bù trễ GPS
- [x] **Vector trạng thái ngang:** $\mathbf{x}_{\text{horiz}} = [x, y, v_x, v_y, a_{\text{bias\_x}}, a_{\text{bias\_y}}]^T$.
- [x] **Đồng bộ thời gian GPS:** Timestamp lúc nhận xong byte cuối của gói UBX trừ đi trễ truyền thông đã đo ($\approx 120\text{ms}$).
- [x] Ring Buffer lưu trữ $250\text{ms}$ trạng thái quán tính gần nhất (@ 50Hz) để ghép đúng thời điểm đo của GPS (triệt tiêu méo elip khi bay vòng).
- [x] **Cổng Innovation & Cơ chế Reset:** Cổng kiểm tra sai số $5.0\text{m}$.

#### 6.3. Giới hạn Dead Reckoning & Failsafe mất GPS
- [x] Dead Reckoning chỉ duy trì tối đa **2.0 đến 3.0 giây**.
- [x] Sau 3 giây mất tín hiệu GPS (hoặc `hAcc > 2.5m`): **Tự động chuyển cờ `gps_lost = TRUE`**, cảnh báo an toàn cấm Position-Hold.
- [x] **Nghiệm thu phần cứng Pixhawk 2.4.8:** Predict chỉ tốn 215 cycles FPU (~1.28µs, CPU load 0.12%), Update GPS 203 cycles, Seqlock 1000/1000 atomic reads OK, lệnh CLI `pos` và `pos_test` PASS.

---

### MỤC LỚN 7: BẢO VỆ AN TOÀN ĐỘNG HỌC, GHI LOG & ĐỒNG BỘ TELEMETRY

#### 7.1. Ghi Log tốc độ cao phân tích rung động (High-Rate Blackbox Logging)
- [x] Ghi dữ liệu Gyro thô và Gyro sau lọc ở tần số **1000 Hz** qua Lock-free Ring Buffer 16KB (`LOG_TYPE_FAST_IMU`) và luồng `LoggerThread` 50Hz (ưu tiên thấp, không chặn luồng điều khiển) để trích xuất phân tích FFT rung cánh quạt.

#### 7.2. Failsafe Debounce & Chống Spike Rung Chấn
- [x] Chế độ Angle / Stabilize: Ngắt động cơ khi nghiêng $> 60^\circ$ có **debounce $500\text{ms}$**, đồng thời kiểm tra chéo vận tốc con quay $|\omega| < 300^\circ/\text{s}$ và cờ bão hòa Clipping không kích hoạt để chống trường hợp spike rung cơ học làm nhảy góc roll ảo $170^\circ$.

#### 7.3. Đồng bộ Telemetry GCS hiệu quả
- [x] Gửi gói tin Quaternion $\mathbf{q}$ qua UART Telemetry ở tần số **25 Hz - 30 Hz** (tránh nghẽn baud 57600).
- [x] GCS `aero-rust-gcs` sử dụng nội suy tuyến tính góc (Slerp) để render 3D và chân trời nhân tạo PFD mượt mà ở **60 FPS**.
- [x] **Nghiệm thu phần cứng Pixhawk 2.4.8:** Lệnh CLI `safety_test` PASS 100%. Đóng gói hoàn tất toàn bộ Tầng 3 (Layer 3 State Estimation & Sensor Fusion).

---

## 🔬 6. BỘ TIÊU CHÍ NGHIỆM THU ĐO KIỂM THỰC TẾ & THAM CHIẾU PX4

| Hạng mục kiểm tra | Phương pháp đo kiểm | Tiêu chí đạt chuẩn (Pass) |
|---|---|---|
| **Thời gian tính toán AHRS** | Đo chu kỳ clock Cortex-M4F bằng ARM DWT register | $\le 2000$ cycles ($< 12\mu s$ tại 168MHz, tức $< 1.2\%$ CPU @ 1kHz) |
| **Trôi góc Yaw khi đứng yên** | Đặt FC trên bàn phẳng yên tĩnh trong 10 phút sau khi calib | Trôi góc $< 1.0^\circ/\text{phút}$ |
| **Góc Roll/Pitch khi nghiêng tĩnh** | Đo đối chiếu với thước nivo điện tử góc nghiêng $30^\circ, 45^\circ$ | Sai số góc $< 0.8^\circ$ |
| **Khóa trọng lực khi lượn cua** | Kiểm chứng bằng replay log chuyến bay / SITL | Không bị trôi góc chân trời quá $3.0^\circ$ |
| **Trôi độ cao tĩnh (Baro + Accel Z)**| Đặt FC yên trên bàn trong 5 phút | Độ cao trôi dạt $< \pm 0.15\text{m}$, vận tốc $v_z < \pm 0.05\text{m/s}$ |
| **Đáp ứng nấc thang độ cao** | Nhấc nhanh FC lên cao $1.0\text{m}$ bằng tay | Độ cao bám tức thì, trễ $< 0.1\text{s}$, overshoot $< 5\%$ |
| **Khử rung chấn (Vibration Rejection)** | Chạy động cơ có cánh quạt trên giá thử an toàn (Test Bench) | Tín hiệu Gyro lọc sạch răng cưa, RMS rung chấn $< 0.05\text{ rad/s}$ |
| **PX4 Reference Log Replay** | Replay file log IMU thô bay thực tế từ PX4 (`SDLOG_PROFILE`) | Góc Roll/Pitch bám sát EKF2 / Q-estimator trong khoảng sai số $\le 2.0^\circ$ |
| **Chống ép kiểu double ngầm** | Biên dịch với cờ `-Wdouble-promotion` | 0 cảnh báo ép kiểu double |
