# LỘ TRÌNH QUY HOẠCH CHI TIẾT TẦNG 3: STATE ESTIMATION & SENSOR FUSION
> **Dự án:** Flight-Controller (Pixhawk 2.4.8 STM32F427VIT6 Cortex-M4F 168MHz + ChibiOS RTOS)  
> **Mục tiêu:** Ước lượng vector trạng thái động học UAV $\mathbf{x}(t)$ thời gian thực: chuẩn xác, không trễ pha, ổn định số học, chịu lỗi cảm biến và kiểm chứng đo đạc thực tế.

---

## 🏛️ 1. PHÂN TÍCH KIẾN TRÚC: MAHONY AHRS & INERTIAL NAV VS. PX4 FULL EKF2

### 1.1. Lý do thực tế không dùng Full EKF2 (24 trạng thái) trên STM32F427
- **Bản chất thuật toán:** PX4 EKF2 cập nhật tuần tự từng đại lượng vô hướng (scalar measurement updates) chứ không đảo ma trận hiệp phương sai kích thước $24 \times 24$, đồng thời áp dụng kỹ thuật cưỡng bức đối xứng (covariance symmetry enforcement) và kẹp cận phương sai để duy trì tính xác định dương trên số thực 32-bit. EKF2 đã chạy thành công trên STM32F4 nhiều năm.
- **Rào cản chính trên hệ thống này:**
  1. **Chi phí CPU & Flash:** EKF2 chiếm dụng $20\% - 35\%$ thời gian tính toán của Cortex-M4F và hàng chục kilobyte bộ nhớ Flash/RAM. Khi chạy đồng thời với Telemetry, Logger, USB CDC và các luồng điều khiển, ngân sách thời gian thực trở nên rất hạn hẹp.
  2. **Độ phức tạp gỡ lỗi (Tuning Complexity):** Với hơn 40 tham số phương sai nhiễu $Q$ và $R$, việc hiệu chuẩn EKF2 trên phần cứng tự chế cực kỳ khó khăn; một tham số lệch chuẩn có thể khiến filter học sai bias cảm biến trong trạng thái bay động học cao.
  3. **Kiến trúc phân tầng độc lập (Modular Decoupling):** Khi tách rời bộ ước lượng góc (AHRS) và bộ ước lượng độ cao/vị trí (Inertial Navigation), lỗi dữ liệu từ GPS hoặc khí áp kế (Baro) **không thể làm sụp đổ góc nghiêng Roll/Pitch**. Máy bay luôn duy trì được khả năng tự cân bằng trong mọi tình huống mất tín hiệu định vị.

### 1.2. Lựa chọn kiến trúc: Mahony AHRS + Bộ lọc quán tính bổ sung (Inertial Nav)
- **Ước lượng tư thế góc (Attitude):** Thuật toán Mahony AHRS hoạt động trên không gian nhóm quay $\text{SO}(3)$ bằng Quaternion, giải thuật PI bù trôi con quay, tải CPU $< 1.5\%$ trên Cortex-M4F.
- **Ước lượng độ cao (Vertical):** Bộ lọc quán tính bổ sung bậc 3 (3rd-Order Complementary Filter) kết hợp gia tốc thẳng đứng $a_z$ (@ 1000 Hz) và độ cao khí áp kế (@ 50 Hz), tương tự kiến trúc `AP_InertialNav` của ArduPilot.
- **Ước lượng vị trí ngang (Horizontal):** Bộ lọc quán tính bổ sung 6 trạng thái ($x, y, v_x, v_y, a_{\text{bias\_x}}, a_{\text{bias\_y}}$) dung hợp vận tốc Doppler GPS + tọa độ vị trí GPS với bộ đệm trễ Ring Buffer.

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
     - Vector ước lượng hướng lên (ngược trọng lực) theo hệ thân: $\mathbf{v}_{\text{up}} = -\mathbf{R}^T [0, 0, 1]^T = [-R_{31}, -R_{32}, -R_{33}]^T$ (hướng về trục $-Z_b$).
   - **Khử trọng lực trong hệ NED:**
     $$\mathbf{a}_n = \mathbf{R}(\mathbf{q}) \cdot \mathbf{a}_{\text{body}} + \begin{bmatrix} 0 \\ 0 \\ g \end{bmatrix}$$
     Khi nằm yên: $\mathbf{R} \cdot [0, 0, -g]^T + [0, 0, g]^T = [0, 0, 0]^T$ (Gia tốc thẳng đứng bằng đúng 0).

---

## ⚠️ 3. BẢNG PHÒNG VỆ CÁC BẪY VẬT LÝ ĐỘNG HỌC

| STT | Hiện tượng vật lý | Hậu quả thực tế | Giải pháp kỹ thuật chuẩn xác |
|---|---|---|---|
| **1** | **Cua đồng điều phối (Coordinated Turn)** | Khi cua nghiêng $\theta$, lực nâng $1/\cos\theta \cdot g$ hướng dọc trục thân khiến gia tốc kế tưởng nhầm máy bay đang bằng phẳng. Nếu dùng cổng cứng rộng ($\delta_{\text{max}} = 0.35g$), ở góc $30^\circ$ Mahony vẫn tin Accel $80\%$, kéo sụp góc roll ước lượng về $0^\circ$ chỉ trong $2.5\text{s}$. | **Thu hẹp cổng gia tốc & Giảm tin theo tốc độ quay:**<br>- Thu hẹp $\delta_{\text{max}} = 0.12g$ (cửa sổ $0.88g - 1.12g$).<br>- Hệ số suy giảm theo con quay: $w_{\omega} = \frac{1}{1 + (\|\mathbf{\omega}\| / \omega_{\text{th}})^2}$ với $\omega_{\text{th}} = 50^\circ/\text{s}$.<br>- Trọng số tổng hợp: $w_a = w_{\text{mag}} \cdot w_{\omega}$.<br>- Dài hạn: Bù gia tốc hướng tâm bằng $\mathbf{a}_{\text{centripetal}} = \mathbf{v}_{\text{GPS}} \times \mathbf{\omega}$. |
| **2** | **Nhiễu từ trường làm méo góc Roll/Pitch** | Nếu dùng tích có hướng 3D đầy đủ $\mathbf{m} \times \mathbf{w}$, dị thường từ hoặc dòng động cơ sẽ làm lệch cả góc cân bằng Roll và Pitch của máy bay. | **Chiếu sai số từ trường lên mặt phẳng ngang (Heading-Only Correction):**<br>- Sai số từ trường $\mathbf{e}_m$ được chiếu trực tiếp lên trục thẳng đứng thân máy: $e_{\text{yaw}} = (\mathbf{m}_{\text{norm}} \times \mathbf{w}) \cdot \mathbf{v}_{\text{up}}$.<br>- La bàn **CHỈ** sửa sai số trục Yaw qua gain riêng ($K_{p, \text{yaw}}, K_{i, \text{yaw}}$). |
| **3** | **Độ trễ pha cảm biến GPS ($100\text{ms} - 200\text{ms}$)** | Dữ liệu vị trí/vận tốc từ GPS phản ánh trạng thái của quá khứ. Nếu trừ trực tiếp vào trạng thái hiện tại sẽ làm dao động điều khiển vị trí. | **Ring Buffer đồng bộ trễ quán tính (Delayed Observation Matching):**<br>- Lưu vector trạng thái quán tính vào Ring Buffer (độ dài 250ms @ 50Hz).<br>- Dựa vào timestamp MCU khi nhận gói tin UBX trừ độ trễ hiệu chuẩn ($\approx 120\text{ms}$), tua ngược Ring Buffer tìm trạng thái tương ứng để tính innovation. |
| **4** | **Hiệu ứng mặt đất (Ground Effect) & Gió quẩn** | Khi hạ cánh cách đất $< 0.5\text{m}$, luồng gió cánh quạt đập đất dội ngược vào buồng khí áp kế tạo áp suất cao giả tạo $\rightarrow$ Baro báo drone "tụt sâu", FC tự bơm ga làm nảy tưng tưng. | **Máy trạng thái bay (Flight State Machine) & Cửa sổ Ground Effect:**<br>- Trạng thái `LANDING_DESCENT`: khi phi công hạ ga liên tục và độ cao dự đoán sát sàn, tự động giảm tần số tự nhiên $\omega_0$ của bộ lọc độ cao (từ $1.5\text{ rad/s}$ xuống $0.5\text{ rad/s}$), tin vào quán tính để tiếp đất êm. |
| **5** | **Rung chấn vượt ngưỡng (Clipping & SRE)** | Rung cơ học bão hòa $\pm 16g$ cắt đỉnh sóng sin, sinh sai số chỉnh lưu (Sensor Rectification Error) tạo gia tốc ảo hút drone bay vọt lên trời. | **Giám sát Clipping & Tăng độ tin cậy Baro:**<br>- Đếm số mẫu bão hòa $|\text{raw}| \ge 32760$. Nếu vượt $> 10\text{ mẫu/s}$: cảnh báo rung đỏ, tạm giảm tin cậy của Accel Z và hạ $\omega_0$ bộ lọc độ cao để bám theo Baro. |

---

## 🧭 4. BỐN CỘT MỐC BAY THỬ NGHIỆM (FLYABLE MILESTONES) VÀ FAILSAFE

```
┌────────────────────────────────────────────────────────────────────────┐
│ CỘT MỐC 1: BAY CHẾ ĐỘ ACRO / RATE (Thủ công FPV)                        │
│ • Hoàn thành:                                                          │
│   - Mục 1: Toán Quaternion, Fast Math (DWT cycle count).              │
│   - Mục 2: Chuỗi lọc Gyro độ trễ thấp (< 4.2ms) cho vòng Rate.         │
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
│   - Mục 3: Mahony AHRS đồng bộ IMU @ 1000Hz, Soft Accel Gate + |ω|.   │
│   - Mục 4: La bàn ngoài trên cột cắm, chỉ sửa Yaw, bù từ thiên WMM.    │
│   - Hiệu chuẩn: Accel 6 hướng và La bàn 3D Ellipsoid Fit.             │
│   - Safety: Ngắt động cơ góc lật > 60° (chỉ trong chế độ Angle),       │
│     Phát hiện dị thường từ trường (Mag Anomaly Rejection).            │
│ • Kiểm chứng: PFD Horizon trên GCS nghiêng chuẩn 1:1 theo bo mạch;     │
│   test cua đồng điều trên log SITL không bị tụt góc chân trời.         │
└────────────────────────────────────────────────────────────────────────┘
                                 │
                                 ▼
┌────────────────────────────────────────────────────────────────────────┐
│ CỘT MỐC 3: BAY CHẾ ĐỘ ALTITUDE HOLD (Giữ độ cao tự động)               │
│ • Hoàn thành:                                                          │
│   - Mục 5: Khử trọng lực NED, Bộ lọc quán tính bổ sung 3-State         │
│     (gain chuẩn hóa nhân Δt_baro), cửa sổ Ground Effect hạ ω0.        │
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
│   - Failsafe: Mất GPS/HDOP cao -> Chuyển ngay sang Alt-Hold/Land,      │
│     TUYỆT ĐỐI KHÔNG tự tiện kích hoạt Return-to-Home khi thiếu GPS!    │
│ • Kiểm chứng: Drone tự treo ổn định trong vùng bán kính < 1.0m ngoài trời.│
└────────────────────────────────────────────────────────────────────────┘
```

---

## 📦 5. BẢN ĐỒ CHI TIẾT 7 MỤC LỚN TRIỂN KHAI

### MỤC LỚN 1: TOÁN HỌC & CƠ SỞ ĐẠI SỐ (`firmware/src/math/`)

#### 1.1. Thư viện Quaternion 4 chiều (`quaternion.h/.c`)
- [ ] **Định nghĩa kiểu dữ liệu:** Struct `quaternion_t` gồm $[q_0, q_1, q_2, q_3]^T$ (chuẩn Hamilton với scalar $q_0$).
- [ ] **Tối ưu hóa phép quay:**
  - Phép nhân Quaternion: $\mathbf{q}_a \otimes \mathbf{q}_b$.
  - Chuẩn hóa: $\mathbf{q} \leftarrow \mathbf{q} \cdot (1/\sqrt{\mathbf{q}^T \mathbf{q}})$.
- [ ] **Chuyển đổi Quaternion $\leftrightarrow$ Góc Euler (NED/FRD):**
  - $\phi = \text{atan2}(2(q_0 q_1 + q_2 q_3), 1 - 2(q_1^2 + q_2^2))$.
  - $\theta = \text{asin}(\text{clamp}(2(q_0 q_2 - q_3 q_1), -1.0f, 1.0f))$.
  - $\psi = \text{atan2}(2(q_0 q_3 + q_1 q_2), 1 - 2(q_2^2 + q_3^2))$.
- [ ] **Ma trận quay DCM (Direction Cosine Matrix) chuyển Body sang NED:**
  $$\mathbf{R}(\mathbf{q}) = \begin{bmatrix}
  1 - 2(q_2^2 + q_3^2) & 2(q_1 q_2 - q_0 q_3) & 2(q_1 q_3 + q_0 q_2) \\
  2(q_1 q_2 + q_0 q_3) & 1 - 2(q_1^2 + q_3^2) & 2(q_2 q_3 - q_0 q_1) \\
  2(q_1 q_3 - q_0 q_2) & 2(q_2 q_3 + q_0 q_1) & 1 - 2(q_1^2 + q_2^2)
  \end{bmatrix}$$

#### 1.2. Thư viện Số Học Nhanh & Đánh Giá Hiệu Năng (`fast_math.h/.c`)
- [ ] **Khai thác FPU phần cứng:**
  - Cortex-M4F có tập lệnh phần cứng `VSQRT.F32` (14 chu kỳ clock $= 0.083\mu s$).
  - Bật `-fno-math-errno` trong Makefile để `sqrtf(x)` dịch trực tiếp thành `VSQRT.F32`, đạt độ chính xác tuyệt đối mà tốc độ cực nhanh.
- [ ] **Fast Atan2:** Xấp xỉ đa thức đạt sai số tuyệt đối $< 0.05^\circ$.
- [ ] **Cờ kiểm tra trình biên dịch:** Bật `-Wdouble-promotion` trong Makefile (kèm ép kiểu `(double)` tường minh trong các lệnh log `printf`) để ngăn chặn hoàn toàn ép kiểu double ngầm.

---

### MỤC LỚN 2: BỘ LỌC TÍN HIỆU CẢM BIẾN TIỀN XỬ LÝ (`firmware/src/filters/`)

#### 2.1. Phân tách hai chuỗi lọc độc lập (Rate vs Estimation)
1. **Chuỗi lọc Gyro cho Rate PID (Tối thiểu hóa trễ pha, mục tiêu trễ $\le 4.2\text{ms}$):**
   - **Phần cứng DLPF MPU-6000:** `CONFIG = 0x01` (DLPF Gyro 188Hz, trễ $1.9\text{ms}$; Accel 188Hz, trễ $2.0\text{ms}$ theo datasheet).
   - **Bộ lọc Notch tĩnh/động (`filter_notch.h/.c`):** Triệt tiêu dải rung cánh quạt $150 - 200\text{Hz}$ (trễ $\approx 0.5\text{ms}$).
   - **Bộ lọc PT1 nhẹ (`filter_pt1.h/.c`):** Tần số cắt $90\text{Hz}$ ($\tau \approx 1.7\text{ms}$).
   - *Tổng trễ nhóm Gyro:* $1.9 + 0.5 + 1.7 = 4.1\text{ms}$ (Bỏ qua Biquad ở vòng Rate để bảo toàn pha).
2. **Chuỗi lọc Accel cho AHRS & Độ cao (Triệt tiêu tối đa rung chấn):**
   - DLPF phần cứng 188Hz ($2.0\text{ms}$).
   - Bộ lọc thông thấp bậc 2 Butterworth cấu trúc **Transposed Direct Form II** (`filter_biquad.h/.c`) ở tần số cắt $30\text{Hz}$ để gạt sạch toàn bộ sóng rung $150-200\text{Hz}$, chống lỗi chỉnh lưu SRE.

#### 2.2. Bộ lọc trung vị cho Baro (`filter_median.h/.c`)
- [ ] Cửa sổ $N=5$ trượt trên áp suất MS5611.
- [ ] Bù trễ nhóm 2 mẫu ($40\text{ms}$ tại 50Hz) vào mô hình bộ lọc độ cao.

---

### MỤC LỚN 3: ƯỚC LƯỢNG TƯ THẾ GÓC BAY (MAHONY AHRS - `firmware/src/estimation/ahrs/`)

#### 3.1. Đồng bộ luồng và Quản lý thời gian
- [ ] **Kiến trúc luồng:** ISR ngắt EXTI15 DRDY (1000Hz) chỉ ghi nhận timestamp phần cứng `hrt_micros` và phát tín hiệu semaphore giải phóng luồng `FastAHRSThread` (ưu tiên `HIGHPRIO`). **Tuyệt đối không chạy toán Mahony trong ISR**.
- [ ] **Đồng hồ vi giây phần cứng:** Sử dụng Timer phần cứng 32-bit (`TIM5` @ 1MHz) chống tràn trong 71 phút, có cơ chế kẹp thời gian bất thường ($0.5\text{ms} < \Delta t < 5.0\text{ms}$).
- [ ] **Tần số thực thi:** Chạy ở **1000 Hz** (hoặc 500 Hz có tích lũy Delta-Angle, không vứt bỏ mẫu Gyro).

#### 3.2. Thuật toán Mahony AHRS trên hệ trục NED/FRD (`mahony_ahrs.h/.c`)
1. **Dự báo vector hướng lên lý thuyết (ngược trọng lực):**
   $\mathbf{v}_{\text{up}} = [-R_{31}, -R_{32}, -R_{33}]^T$ (hướng về trục $-Z_b$ trong hệ FRD).
2. **Sai số góc nghiêng từ gia tốc kế:**
   $\mathbf{e}_a = \mathbf{a}_{\text{norm}} \times \mathbf{v}_{\text{up}}$.
3. **Cổng trọng số kép (Soft Accel Gate + Con quay):**
   - $\delta_a = |\|\mathbf{a}\| - g| / g$.
   - $w_{\text{mag}} = \text{clamp}\left(1.0f - \left(\frac{\delta_a}{0.12f}\right)^2, 0.0f, 1.0f\right)$.
   - $w_{\omega} = \frac{1.0f}{1.0f + (\|\mathbf{\omega}\| / 0.87f)^2}$ ($0.87\text{ rad/s} \approx 50^\circ/\text{s}$).
   - $w_a = w_{\text{mag}} \cdot w_{\omega}$.
4. **Hiệu chỉnh PI bù trôi Gyro (Sửa đúng dấu hồi tiếp âm):**
   - Nếu $w_a > 0.2f$: tích lũy sai số bias:
     $$\mathbf{b}_{\text{gyro}} \leftarrow \mathbf{b}_{\text{gyro}} + K_i \cdot \mathbf{e}_a \cdot \Delta t$$
   - Giới hạn tích phân: $\|\mathbf{b}_{\text{gyro}}\| \le \text{BIAS\_MAX}$ ($2.0^\circ/\text{s}$).
   - Con quay đã hiệu chỉnh:
     $$\mathbf{\omega}_{\text{corr}} = \mathbf{\omega}_{\text{gyro}} + w_a K_p \mathbf{e}_a + \mathbf{b}_{\text{gyro}}$$
5. **Cập nhật Quaternion bậc 1:**
   $$\mathbf{q}_{k} = \mathbf{q}_{k-1} + \frac{1}{2} \mathbf{q}_{k-1} \otimes \begin{bmatrix} 0 \\ \mathbf{\omega}_{\text{corr}} \end{bmatrix} \Delta t$$
   $$\mathbf{q}_{k} \leftarrow \text{normalize}(\mathbf{q}_{k})$$
- [ ] **Tham số khởi điểm:** $K_p = 0.5f, K_i = 0.01f$.

#### 3.3. Truy xuất an toàn đa luồng (Seqlock / Double-Buffer)
- [ ] Triển khai Seqlock 32-bit sequence counter để luồng PID và Telemetry copy struct mà không bị torn read, không cần Mutex.

---

### MỤC LỚN 4: LA BÀN NGOÀI & KHÓA HƯỚNG BAY (COMPASS & HEADING FUSION)

#### 4.1. Khởi tạo tư thế ban đầu đúng dấu hệ NED/FRD
- [ ] Khi khởi động nằm yên trên bàn ($a_x = 0, a_y = 0, a_z = -g$):
  $$\phi_0 = \text{atan2}(-a_y, -a_z)$$
  $$\theta_0 = \text{atan2}(a_x, \sqrt{a_y^2 + a_z^2})$$
  (Kết quả $\phi_0 = 0^\circ, \theta_0 = 0^\circ$ chuẩn xác tuyệt đối, loại bỏ lỗi quay ngược $180^\circ$).
- [ ] Tính $\psi_0$ từ la bàn ngoài sau khi bù nghiêng theo $\phi_0, \theta_0$ và khởi tạo thẳng vào $\mathbf{q}_0$.

#### 4.2. Hiệu chuẩn Cảm biến (Calibration Suite)
- [ ] **Hiệu chuẩn tĩnh Gyro Bias lúc boot:** Thu thập 1000 mẫu trong 2 giây khi khởi động để triệt tiêu zero-rate tolerance ($\pm 20^\circ/\text{s}$).
- [ ] **Hiệu chuẩn Accel 6 hướng:** Tìm scale factor và offset cho từng trục.
- [ ] **Hiệu chuẩn La bàn 3D (Ellipsoid Fit):** Thuật toán bình phương tối thiểu tìm Hard-iron và Soft-iron scale matrix lưu vào FRAM.

#### 4.3. Dung hợp từ trường chỉ sửa góc Yaw & Ước lượng Gyro Z Bias
- [ ] Vector tham chiếu chuẩn Bắc - Dưới: $\mathbf{b} = [\sqrt{h_x^2 + h_y^2}, 0, h_z]^T$.
- [ ] Vector từ trường dự kiến theo thân máy: $\mathbf{w} = \mathbf{R}^T(\mathbf{q}) \cdot \mathbf{b}$.
- [ ] **Chiếu sai số lên trục Z:**
  $$e_{\text{yaw}} = (\mathbf{m}_{\text{norm}} \times \mathbf{w}) \cdot \mathbf{v}_{\text{up}}$$
- [ ] Hiệu chỉnh riêng cho trục Yaw:
  $$b_{\text{gyro, z}} \leftarrow b_{\text{gyro, z}} + K_{i, \text{yaw}} \cdot e_{\text{yaw}} \cdot \Delta t$$
  $$\mathbf{\omega}_{\text{corr}} \leftarrow \mathbf{\omega}_{\text{corr}} + (K_{p, \text{yaw}} \cdot e_{\text{yaw}}) \cdot \mathbf{v}_{\text{up}} + \begin{bmatrix} 0 \\ 0 \\ b_{\text{gyro, z}} \end{bmatrix}$$
- [ ] **Mag Anomaly Rejection:** Nếu độ lớn $\|\mathbf{m}\|$ lệch $> 25\%$ hoặc góc nghiêng từ trường (Dip Angle) lệch $> 10^\circ$ so với bảng tra WMM $\rightarrow$ Ngắt la bàn, giữ hướng bằng Gyro thuần túy.
- [ ] **CompassMot:** Quy trình đo dòng pin $I_{\text{batt}}$ từ $0-100\%$ ga trên giá thử để xác định vector $\mathbf{K}_{\text{mot}}$.

---

### MỤC LỚN 5: ƯỚC LƯỢNG ĐỘ CAO & VẬN TỐC LEO (ALTITUDE ESTIMATION - `firmware/src/estimation/altitude/`)

#### 5.1. Khử trọng lực chuẩn xác theo hệ NED
- [ ] Chuyển gia tốc thân máy FRD sang trục Z của hệ NED và khử trọng trường:
  $$a_{z, n} = R_{31} a_x + R_{32} a_y + R_{33} a_z + g$$
  Khi nằm yên: $a_{z, n} = 0$. Gia tốc hướng lên: $a_{\text{up}} = -a_{z, n}$.

#### 5.2. Bộ lọc quán tính bổ sung 3 trạng thái (Gain nhân $\Delta t_{\text{baro}}$ chuẩn xác)
- [ ] **Vector trạng thái:** $\mathbf{x} = [z, v_z, a_{\text{bias}}]^T$ (trong đó $z$ là độ cao theo trục NED, hướng xuống đất).
- [ ] **Dự báo quán tính (Predict @ 1000 Hz):**
  $$a_{\text{corr}} = a_{z, n} - a_{\text{bias}}$$
  $$z_{k} = z_{k-1} + v_{z, k-1} \Delta t + \frac{1}{2} a_{\text{corr}} \Delta t^2$$
  $$v_{z, k} = v_{z, k-1} + a_{\text{corr}} \Delta t$$
- [ ] **Hiệu chỉnh theo khí áp kế (Update @ 50 Hz):**
  - Chuyển độ cao Baro sang hệ NED: $z_{\text{baro, NED}} = -(\text{alt}_{\text{baro}} - \text{alt}_{\text{ref}})$.
  - Sai số quan sát: $\tilde{z} = z_{\text{baro, NED}} - z_{k}$.
  - **Cập nhật trạng thái rời rạc (Bắt buộc nhân $\Delta t_{\text{baro}} = 0.02\text{s}$):**
    $$z_{k} \leftarrow z_{k} + (K_1 \cdot \Delta t_{\text{baro}}) \cdot \tilde{z}$$
    $$v_{z, k} \leftarrow v_{z, k} + (K_2 \cdot \Delta t_{\text{baro}}) \cdot \tilde{z}$$
    $$a_{\text{bias}} \leftarrow a_{\text{bias}} - (K_3 \cdot \Delta t_{\text{baro}}) \cdot \tilde{z}$$
  - **Hệ số Gain theo tần số tự nhiên $\omega_0 = 1.5\text{ rad/s}$:**
    $$K_1 = 3\omega_0 = 4.5, \quad K_2 = 3\omega_0^2 = 6.75, \quad K_3 = \omega_0^3 = 3.375$$

#### 5.3. Cửa sổ Ground Effect & Máy trạng thái tiếp đất
- [ ] Trong trạng thái máy bay đang hạ cánh (`LANDING_DESCENT` với ga thấp liên tục), kích hoạt cửa sổ Ground Effect: đồng bộ giảm $\omega_0$ từ $1.5\text{ rad/s}$ xuống $0.5\text{ rad/s}$ (cả 3 gain $K_1, K_2, K_3$ đều giảm đồng bộ) để chống hiện tượng nảy máy bay.

---

### MỤC LỚN 6: ƯỚC LƯỢNG VỊ TRÍ & VẬN TỐC NGANG (HORIZONTAL POSITION ESTIMATION)

#### 6.1. Xử lý tọa độ GPS `int32_t` $10^{-7\circ}$ & Vận tốc Doppler
- [ ] Giữ nguyên Lat/Lon dạng số nguyên `int32_t`. Khóa Home $\text{Lat}_0, \text{Lon}_0$.
- [ ] Quy đổi khoảng cách sang mét phẳng NED:
  $$x_{\text{North}} = (\text{Lat} - \text{Lat}_0) \cdot 10^{-7} \cdot \frac{\pi}{180} \cdot R_{\text{earth}}$$
  $$y_{\text{East}} = (\text{Lon} - \text{Lon}_0) \cdot 10^{-7} \cdot \frac{\pi}{180} \cdot R_{\text{earth}} \cdot \cos(\text{Lat}_0)$$
- [ ] Trích xuất trực tiếp vận tốc Doppler Bắc/Đông ($v_{\text{N, gps}}, v_{\text{E, gps}}$) từ gói tin `UBX-NAV-PVT` (chính xác hơn vi phân vị trí rất nhiều).

#### 6.2. Bộ lọc quán tính ngang 6 trạng thái & Ring Buffer bù trễ GPS
- [ ] **Vector trạng thái ngang:** $\mathbf{x}_{\text{horiz}} = [x, y, v_x, v_y, a_{\text{bias\_x}}, a_{\text{bias\_y}}]^T$.
- [ ] **Đồng bộ thời gian GPS:** Timestamp lúc nhận xong byte cuối của gói UBX trừ đi trễ truyền thông đã đo ($\approx 120\text{ms}$).
- [ ] Ring Buffer lưu trữ $250\text{ms}$ trạng thái quán tính gần nhất (@ 50Hz) để ghép đúng thời điểm đo của GPS.
- [ ] **Cổng Innovation & Cơ chế Reset:** Cổng kiểm tra sai số $3.0\text{m}$. Nếu bản đo GPS bị từ chối liên tục quá 10 chu kỳ ($2.0\text{s}$) $\rightarrow$ Tự động Reset trạng thái vị trí về tọa độ GPS để chống khóa vĩnh viễn do trôi quán tính.

#### 6.3. Giới hạn Dead Reckoning & Failsafe mất GPS
- [ ] Dead Reckoning chỉ duy trì tối đa **2.0 đến 3.0 giây**.
- [ ] Sau 3 giây mất tín hiệu GPS: **Tự động chuyển về Alt-Hold hoặc Land**, tuyệt đối cấm RTH khi mất GPS.

---

### MỤC LỚN 7: BẢO VỆ AN TOÀN ĐỘNG HỌC, GHI LOG & ĐỒNG BỘ TELEMETRY

#### 7.1. Ghi Log tốc độ cao phân tích rung động (High-Rate Blackbox Logging)
- [ ] Ghi dữ liệu Gyro thô và Gyro sau lọc ở tần số **1000 Hz** qua Lock-free Ring Buffer 16KB và luồng `LoggerThread` 50Hz (ưu tiên thấp, không chặn luồng điều khiển) để trích xuất phân tích FFT rung cánh quạt.

#### 7.2. Đồng bộ Telemetry GCS hiệu quả
- [ ] Gửi gói tin Quaternion $\mathbf{q}$ qua UART Telemetry ở tần số **25 Hz - 30 Hz** (tránh nghẽn baud 57600).
- [ ] GCS `aero-rust-gcs` sử dụng nội suy tuyến tính góc (Slerp) để render 3D và chân trời nhân tạo PFD mượt mà ở **60 FPS**.

---

## 🔬 6. BỘ TIÊU CHÍ NGHIỆM THU ĐO KIỂM THỰC TẾ (BENCHMARKS & ACCEPTANCE CRITERIA)

| Hạng mục kiểm tra | Phương pháp đo kiểm | Tiêu chí đạt chuẩn (Pass) |
|---|---|---|
| **Thời gian tính toán AHRS** | Đo chu kỳ clock Cortex-M4F bằng ARM DWT register | $\le 2000$ cycles ($< 12\mu s$ tại 168MHz, tức $< 1.2\%$ CPU @ 1kHz) |
| **Trôi góc Yaw khi đứng yên** | Đặt FC trên bàn phẳng yên tĩnh trong 10 phút sau khi calib | Trôi góc $< 1.0^\circ/\text{phút}$ |
| **Góc Roll/Pitch khi nghiêng tĩnh** | Đo đối chiếu với thước nivo điện tử góc nghiêng $30^\circ, 45^\circ$ | Sai số góc $< 0.8^\circ$ |
| **Khóa trọng lực khi lượn cua** | Kiểm chứng bằng replay log chuyến bay / SITL | Không bị trôi góc chân trời quá $3.0^\circ$ |
| **Trôi độ cao tĩnh (Baro + Accel Z)**| Đặt FC yên trên bàn trong 5 phút | Độ cao trôi dạt $< \pm 0.15\text{m}$, vận tốc $v_z < \pm 0.05\text{m/s}$ |
| **Đáp ứng nấc thang độ cao** | Nhấc nhanh FC lên cao $1.0\text{m}$ bằng tay | Độ cao bám tức thì, trễ $< 0.1\text{s}$, overshoot $< 5\%$ |
| **Khử rung chấn (Vibration Rejection)** | Chạy động cơ có cánh quạt trên giá thử an toàn (Test Bench) | Tín hiệu Gyro lọc sạch răng cưa, RMS rung chấn $< 0.05\text{ rad/s}$ |
| **Chống ép kiểu double ngầm** | Biên dịch với cờ `-Wdouble-promotion` | 0 cảnh báo ép kiểu double |
