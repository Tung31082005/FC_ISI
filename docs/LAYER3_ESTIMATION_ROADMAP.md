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
- **Ước lượng vị trí ngang (Horizontal):** Bộ lọc quán tính bổ sung trục $X/Y$ hoặc Linear Kalman Filter cỡ nhỏ (4 trạng thái: $x, y, v_x, v_y$), kết hợp bộ đệm trễ bù pha cho GPS.

---

## 🧭 2. QUY ƯỚC HỆ TỌA ĐỘ DUY NHẤT (UNIFIED COORDINATE FRAMES)

Để loại bỏ hoàn toàn nguy cơ xung đột dấu giữa các module, toàn bộ dự án tuân thủ nghiêm ngặt **chuẩn hàng không NED / FRD**:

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
     - Vector ước lượng trọng trường từ tư thế: $\mathbf{v}_{\text{est}} = -\mathbf{R}^T [0, 0, 1]^T = [-R_{31}, -R_{32}, -R_{33}]^T$.
   - **Khử trọng lực trong hệ NED:**
     $$\mathbf{a}_n = \mathbf{R}(\mathbf{q}) \cdot \mathbf{a}_{\text{body}} + \begin{bmatrix} 0 \\ 0 \\ g \end{bmatrix}$$
     Khi nằm yên: $\mathbf{R} \cdot [0, 0, -g]^T + [0, 0, g]^T = [0, 0, 0]^T$ (Gia tốc thẳng đứng bằng đúng 0).

---

## ⚠️ 3. NĂM BẪY VẬT LÝ ĐỘNG HỌC & CHIẾN LƯỢC BẢO VỆ CHUẨN XÁC

| STT | Hiện tượng vật lý | Hậu quả thực tế | Giải pháp kỹ thuật chuẩn xác |
|---|---|---|---|
| **1** | **Gia tốc lực nâng & Lực cản khi nghiêng** | Multirotor khi bay ổn định góc nghiêng $\theta$ chịu lực nâng $1/\cos\theta \cdot g$. Nghiêng $30^\circ$ thì $\|\mathbf{a}\| \approx 1.155g$; khi thốc ga/leo cao $\|\mathbf{a}\|$ vọt lên $1.5g - 2.0g$. Nếu dùng cổng cứng $\pm 0.15g$ sẽ ngắt vĩnh viễn hiệu chỉnh Accel, làm trôi góc chân trời. | **Trọng số mềm (Soft Accel Gating) & Khóa tích phân:**<br>- Tính độ lệch: $\delta_a = |\|\mathbf{a}\| - g| / g$.<br>- Trọng số suy giảm mượt: $w_a = \max\left(0.0f, 1.0f - \left(\frac{\delta_a}{\delta_{\text{max}}}\right)^2\right)$ với $\delta_{\text{max}} \approx 0.35g$.<br>- Áp dụng hệ số: $K_{p, \text{eff}} = w_a \cdot K_p$.<br>- **Đóng băng tích phân $K_i$** khi $w_a < 0.2f$ để chống windup.<br>- Kẹp ngưỡng chống tràn $K_i \cdot \int \mathbf{e} \le \text{BIAS\_LIMIT}$ ($2^\circ/\text{s}$). |
| **2** | **Nhiễu từ trường làm méo góc Roll/Pitch** | Nếu dùng tích có hướng 3D đầy đủ $\mathbf{m} \times \mathbf{w}$, dị thường từ hoặc dòng động cơ sẽ làm lệch cả góc cân bằng Roll và Pitch của máy bay. | **Chiếu sai số từ trường lên mặt phẳng ngang (Heading-Only Correction):**<br>- Sai số từ trường $\mathbf{e}_m$ được chiếu trực tiếp lên trục thẳng đứng của thân máy bay: $e_{m, z} = (\mathbf{m}_{\text{norm}} \times \mathbf{w}) \cdot \mathbf{v}_{\text{gravity}}$.<br>- La bàn **CHỈ** được phép can thiệp vào sai số trục Yaw, hoàn toàn cách ly với Roll/Pitch. |
| **3** | **Độ trễ pha cảm biến GPS ($100\text{ms} - 200\text{ms}$)** | Dữ liệu vị trí/vận tốc từ GPS phản ánh trạng thái của quá khứ. Nếu trừ trực tiếp vào trạng thái hiện tại sẽ làm dao động điều khiển vị trí. | **Ring Buffer đồng bộ trễ quán tính (Delayed Observation Matching):**<br>- Lưu vector trạng thái quán tính vào Ring Buffer (độ dài 250ms @ 50Hz).<br>- Dựa vào timestamp của gói tin UBX, tua ngược bộ đệm tìm trạng thái tại đúng thời điểm vệ tinh thu nhận để tính innovation. |
| **4** | **Hiệu ứng mặt đất (Ground Effect) & Gió quẩn** | Khi hạ cánh cách đất $< 0.5\text{m}$, luồng gió cánh quạt đập đất dội ngược vào buồng khí áp kế tạo áp suất cao giả tạo $\rightarrow$ Baro báo drone "tụt sâu", FC tự bơm ga làm nảy tưng tưng. Không thể dùng $z < 0.5\text{m}$ đang ước lượng để khóa Baro vì tạo vòng lặp luẩn quẩn (circular dependency). | **Bộ nhận diện hạ cánh (Land Detector) & Tăng phương sai nhiễu đo:**<br>- Land Detector kích hoạt khi: Throttle $< \text{MIN\_HOVER}$, vận tốc leo $|v_z| < 0.15\text{m/s}$ trong 0.5s.<br>- Khi Land Detector tích cực, **tăng trọng số nhiễu đo Baro lên 10 lần** (hoặc giảm gain hiệu chỉnh $K_1$), tin vào gia tốc kế để tiếp đất êm dịu. |
| **5** | **Rung chấn vượt ngưỡng (Clipping & SRE)** | Rung cơ học bão hòa $\pm 16g$ cắt đỉnh sóng sin, sinh sai số chỉnh lưu (Sensor Rectification Error) tạo gia tốc ảo hút drone bay vọt lên trời. | **Giảm trọng số Accel & Giám sát Clipping:**<br>- Đếm số lần chạm trần $\pm 16g$ trong cửa sổ 1 giây.<br>- Khi Clipping Rate vượt ngưỡng: cảnh báo rung đỏ, tạm giảm trọng số tin cậy của Accel, duy trì ước lượng bằng Gyro/Baro. **Tuyệt đối không tự ngắt động cơ hay hạ cánh khẩn cấp đột ngột** khi đang bay cao vì nguy hiểm hơn. |

---

## 🧭 4. BỐN CỘT MỐC BAY THỬ NGHIỆM (FLYABLE MILESTONES) VÀ FAILSAFE TÍCH HỢP

> [!IMPORTANT]
> **Quy tắc an toàn cốt tử:** Module Failsafe (mất RC, pin cạn, góc nghiêng lật $> 60^\circ$, cảm biến lỗi) phải được kích hoạt và kiểm thử **ngay từ Cột Mốc 1**, không được trì hoãn đến cuối dự án!

```
┌────────────────────────────────────────────────────────────────────────┐
│ CỘT MỐC 1: BAY CHẾ ĐỘ ACRO / RATE (Thủ công FPV)                        │
│ • Hoàn thành:                                                          │
│   - Mục 1: Toán Quaternion, Fast Math (DWT cycle count).              │
│   - Mục 2: Bộ lọc Gyro (PT1, Notch, Biquad Transposed DF-II).         │
│   - Mục 7: High-rate Blackbox Logging (Gyro thô & lọc @ 1000Hz).       │
│   - Safety: Failsafe mất sóng RC (Kill Switch), Ngắt động cơ góc lật.  │
│ • Kiểm chứng: Cầm bo lắc trên tay, đồ thị Rate p, q, r trên GCS phản   │
│   xạ tức thì, trễ pha chuỗi lọc < 3ms, không có răng cưa cơ học.       │
└────────────────────────────────────────────────────────────────────────┘
                                 │
                                 ▼
┌────────────────────────────────────────────────────────────────────────┐
│ CỘT MỐC 2: BAY CHẾ ĐỘ ANGLE / STABILIZE (Tự giữ thăng bằng)            │
│ • Hoàn thành:                                                          │
│   - Mục 3: Mahony AHRS đồng bộ IMU @ 1000Hz / 500Hz, Soft Accel Gate.  │
│   - Mục 4: La bàn ngoài trên cột cắm, chỉ sửa Yaw, bù từ thiên WMM.    │
│   - Failsafe: Phát hiện IMU treo/đơ, tự ngắt sửa góc chuyển về Acro.   │
│ • Kiểm chứng: PFD Horizon trên GCS nghiêng chuẩn 1:1 theo bo mạch;     │
│   thực hiện test lượn cua góc nghiêng 45° không bị tụt góc chân trời.  │
└────────────────────────────────────────────────────────────────────────┘
                                 │
                                 ▼
┌────────────────────────────────────────────────────────────────────────┐
│ CỘT MỐC 3: BAY CHẾ ĐỘ ALTITUDE HOLD (Giữ độ cao tự động)               │
│ • Hoàn thành:                                                          │
│   - Mục 5: Khử trọng lực NED, Bộ lọc quán tính bổ sung 3-State.        │
│   - Land Detector, bù trễ Baro Median, chống hiệu ứng mặt đất.         │
│   - Failsafe: Mất Baro tự động chuyển về chế độ Angle cảnh báo pilot. │
│ • Kiểm chứng: Thổi gió hoặc di chuyển nâng hạ FC, độ cao z và vz       │
│   mượt mà, sai số tĩnh < 0.15m, không giật nảy khi chạm sàn.           │
└────────────────────────────────────────────────────────────────────────┘
                                 │
                                 ▼
┌────────────────────────────────────────────────────────────────────────┐
│ CỘT MỐC 4: BAY CHẾ ĐỘ POSITION HOLD (Treo định vị ngoài trời)          │
│ • Hoàn thành:                                                          │
│   - Mục 6: Đổi tọa độ Lat/Lon (int32) sang NED phẳng mét,              │
│     bộ lọc quán tính bổ sung vị trí ngang, đệm trễ Ring Buffer GPS.   │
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
- [ ] **Đo kiểm lệnh phần cứng vs Xấp xỉ:**
  - Cortex-M4F có tập lệnh phần cứng `VSQRT.F32` (khoảng 14 chu kỳ clock $= 0.083\mu s$).
  - So sánh tốc độ và độ chính xác của `1.0f / sqrtf(x)` (dùng `VSQRT.F32` với cờ `-fno-math-errno`) so với Fast Inverse Sqrt (1 vòng Newton-Raphson sai số $\approx 0.17\%$). Ưu tiên độ chính xác cho Quaternion.
- [ ] **Fast Atan2:** Đạt sai số tuyệt đối $< 0.05^\circ$ để tính góc hướng la bàn.
- [ ] **Thêm cờ kiểm tra trình biên dịch:** Bật `-Wdouble-promotion` trong Makefile để phát hiện và ngăn chặn mọi biểu thức ép kiểu double ngầm gây chậm FPU.

---

### MỤC LỚN 2: BỘ LỌC TÍN HIỆU CẢM BIẾN TIỀN XỬ LÝ (`firmware/src/filters/`)

#### 2.1. Cấu hình phần cứng DLPF MPU-6000 chống Aliasing
- [ ] Cấu hình thanh ghi `CONFIG = 0x01` (DLPF Gyro 188Hz, trễ 1.9ms; Accel 184Hz, trễ 5.8ms) trước khi đẩy dữ liệu vào ngắt DRDY 1000Hz để triệt tiêu hiện tượng gấp băng tần (aliasing) của các rung động cơ học trên 500Hz.

#### 2.2. Bộ lọc thông thấp bậc 1 (PT1 - `filter_pt1.h/.c`)
- [ ] Công thức: $y[k] = y[k-1] + \alpha (x[k] - y[k-1])$ với $\alpha = \frac{\Delta t}{\tau + \Delta t}$, $\tau = \frac{1}{2\pi f_c}$.
- [ ] Tần số cắt khuyến nghị: $f_c = 60\text{ Hz} - 90\text{ Hz}$ (tránh đặt quá thấp làm trễ pha vòng Rate PID).

#### 2.3. Bộ lọc thông thấp bậc 2 Butterworth cấu trúc Transposed Direct Form II (`filter_biquad.h/.c`)
- [ ] Sử dụng cấu trúc **Transposed Direct Form II** nhằm tối ưu độ ổn định số học và giảm thiểu hiện tượng làm tròn trên FPU 32-bit:
  $$y[k] = b_0 x[k] + d_1[k-1]$$
  $$d_1[k] = b_1 x[k] - a_1 y[k] + d_2[k-1]$$
  $$d_2[k] = b_2 x[k] - a_2 y[k]$$
- [ ] Tính toán tổng trễ nhóm (Group Delay): $\tau_{\text{total}} = \tau_{\text{DLPF}} + \tau_{\text{PT1}} + \tau_{\text{Biquad}} \le 4.0\text{ ms}$.

#### 2.4. Bộ lọc Notch (Khoét rãnh) & Định hướng Dynamic Notch (`filter_notch.h/.c`)
- [ ] Giai đoạn 1: Triệt tiêu tần số rung cơ bản của cánh quạt tại dải tĩnh $150\text{ Hz} - 200\text{ Hz}$.
- [ ] Giai đoạn 2: Lộ trình cập nhật tần số trung tâm $f_{\text{center}}$ theo tay ga Throttle hoặc RPM DShot.

#### 2.5. Bộ lọc trung vị (Median Filter - `filter_median.h/.c`)
- [ ] Áp dụng cho áp suất Baro MS5611: cửa sổ $N=5$.
- [ ] Độ trễ nhóm tương đương: 2 chu kỳ lấy mẫu ($40\text{ ms}$ tại tần số Baro 50Hz) $\rightarrow$ đưa vào mô hình bù pha của bộ lọc độ cao.

---

### MỤC LỚN 3: ƯỚC LƯỢNG TƯ THẾ GÓC BAY (MAHONY AHRS - `firmware/src/estimation/ahrs/`)

#### 3.1. Tần số và Đồng bộ chu kỳ tích phân
- [ ] **Tần số thực thi:** Chạy trực tiếp ở **1000 Hz** (ngay trong luồng ngắt DRDY của MPU-6000) hoặc **500 Hz** (mỗi 2 nhịp ngắt một lần, chia đôi chẵn). **Tuyệt đối không dùng 400Hz** để tránh jitter và aliasing.
- [ ] **Đo chu kỳ $\Delta t$ thực tế:** Tích phân theo vi giây đo thật từ bộ đếm ARM DWT (`hrt_micros`), không dùng $\Delta t$ hằng số để chống sai số khi CPU bị ngắt chen ngang.

#### 3.2. Thuật toán cốt lõi Mahony AHRS trên hệ trục NED/FRD (`mahony_ahrs.h/.c`)
1. **Dự báo trọng lực lý thuyết:**
   $\mathbf{v} = [-R_{31}, -R_{32}, -R_{33}]^T$ (hướng thẳng xuống dưới đáy thân máy trong hệ FRD).
2. **Sai số góc nghiêng từ Accel:**
   $\mathbf{e}_a = \mathbf{a}_{\text{norm}} \times \mathbf{v}$.
3. **Cổng trọng số mềm (Soft Accel Gating):**
   - $\delta_a = |\|\mathbf{a}\| - g| / g$.
   - $w_a = \text{clamp}\left(1.0f - \left(\frac{\delta_a}{0.35f}\right)^2, 0.0f, 1.0f\right)$.
4. **Hiệu chỉnh PI bù trôi Gyro:**
   - Nếu $w_a > 0.2f$: tích lũy sai số bias $\mathbf{b}_{\text{gyro}} \leftarrow \mathbf{b}_{\text{gyro}} - K_i \cdot \mathbf{e}_a \cdot \Delta t$.
   - Giới hạn tích phân: $\|\mathbf{b}_{\text{gyro}}\| \le \text{BIAS\_MAX}$ ($2^\circ/\text{s}$).
   - Con quay đã hiệu chỉnh: $\mathbf{\omega}_{\text{corr}} = \mathbf{\omega}_{\text{gyro}} + w_a K_p \mathbf{e}_a + \mathbf{b}_{\text{gyro}}$.
5. **Cập nhật Quaternion bậc 1:**
   $$\mathbf{q}_{k} = \mathbf{q}_{k-1} + \frac{1}{2} \mathbf{q}_{k-1} \otimes \begin{bmatrix} 0 \\ \mathbf{\omega}_{\text{corr}} \end{bmatrix} \Delta t$$
   $$\mathbf{q}_{k} \leftarrow \text{normalize}(\mathbf{q}_{k})$$
- [ ] **Thông số khởi điểm khuyến nghị:** $K_p = 0.5f$ (hằng số thời gian hội tụ $\tau \approx 2\text{s}$), $K_i = 0.01f$.

#### 3.3. Truy xuất an toàn đa luồng (Thread-Safe State Snapshot)
- [ ] Triển khai cơ chế **Seqlock** hoặc **Double-Buffering kèm con trỏ nguyên tử** để các luồng Telemetry, Logging và PID đọc dữ liệu tư thế mà không bị tranh chấp dữ liệu (torn read), không dùng Mutex gây trễ ngắt.

---

### MỤC LỚN 4: LA BÀN NGOÀI & KHÓA HƯỚNG BAY (COMPASS & HEADING FUSION)

#### 4.1. Khởi tạo tư thế ban đầu (Initial Alignment)
- [ ] Khi khởi động: drone đứng yên trên mặt đất, tính góc Roll/Pitch trực tiếp từ Accel trung bình 100 mẫu ($\phi = \text{atan2}(a_y, a_z)$, $\theta = \text{atan2}(-a_x, \sqrt{a_y^2 + a_z^2})$), tính Yaw từ la ban ngoài để gán trực tiếp vào $\mathbf{q}_0$, không mất thời gian chờ filter hội tụ.

#### 4.2. Hiệu chuẩn la bàn & Ưu tiên la bàn ngoài
- [ ] Bắt buộc ưu tiên sử dụng la bàn ngoài (HMC5883L/QMC5883L) đặt trên cột cao cách xa dây nguồn pin và ESC.
- [ ] Hỗ trợ hiệu chuẩn Hard-Iron (Offset) và Soft-Iron (Ellipsoid Scale Matrix) lưu vào FRAM.

#### 4.3. Dung hợp từ trường chỉ sửa góc Yaw (Heading-Only Correction)
- [ ] Chuyển vector từ trường sang mặt phẳng ngang: $\mathbf{h} = \mathbf{R}(\mathbf{q}) \cdot \mathbf{m}_{\text{body}}$.
- [ ] Vector tham chiếu chuẩn Bắc - Dưới: $\mathbf{b} = [\sqrt{h_x^2 + h_y^2}, 0, h_z]^T$.
- [ ] Vector từ trường dự kiến theo thân máy: $\mathbf{w} = \mathbf{R}^T(\mathbf{q}) \cdot \mathbf{b}$.
- [ ] **Chiếu sai số lên trục Z (Yaw-Only):**
  $$e_{\text{yaw}} = (\mathbf{m}_{\text{norm}} \times \mathbf{w}) \cdot \mathbf{v}_{\text{est}}$$
  $$\mathbf{e}_m = e_{\text{yaw}} \cdot \mathbf{v}_{\text{est}}$$
  Đảm bảo nhiễu từ trường **tuyệt đối không làm nghiêng góc Roll/Pitch**.

#### 4.4. Bù góc từ thiên WMM & Bù dòng động cơ (CompassMot)
- [ ] Bù góc lệch từ thiên tự động dựa trên tọa độ GPS từ bảng tra WMM.
- [ ] CompassMot: $\mathbf{m}_{\text{comp}} = \mathbf{m}_{\text{raw}} - \mathbf{K}_{\text{mot}} \cdot I_{\text{batt}}$.

---

### MỤC LỚN 5: ƯỚC LƯỢNG ĐỘ CAO & VẬN TỐC LEO (ALTITUDE ESTIMATION - `firmware/src/estimation/altitude/`)

#### 5.1. Khử trọng lực chuẩn xác theo hệ NED
- [ ] Chuyển gia tốc thân máy FRD sang trục Z của hệ NED và khử trọng trường:
  $$a_{z, n} = R_{31} a_x + R_{32} a_y + R_{33} a_z + g$$
  (Do trục Z hệ NED hướng xuống, gia tốc rơi tự do là $+g$; khi nằm yên $a_{z, n} = 0$).
  Gia tốc thẳng đứng hướng lên phục vụ hiển thị: $a_{\text{up}} = -a_{z, n}$.

#### 5.2. Bộ lọc quán tính bổ sung 3 trạng thái (3rd-Order Inertial Complementary Filter)
- [ ] **Vector trạng thái:** $\mathbf{x} = [z, v_z, a_{\text{bias}}]^T$ (Độ cao NED, Vận tốc leo $v_z$, Sai số bias gia tốc kế).
- [ ] **Dự báo quán tính (Predict @ 1000 Hz):**
  $$a_{\text{corr}} = a_{z, n} - a_{\text{bias}}$$
  $$z_{k} = z_{k-1} + v_{z, k-1} \Delta t + \frac{1}{2} a_{\text{corr}} \Delta t^2$$
  $$v_{z, k} = v_{z, k-1} + a_{\text{corr}} \Delta t$$
- [ ] **Hiệu chỉnh theo khí áp kế (Update @ 50 Hz):**
  - Sai số quan sát: $\tilde{z} = z_{\text{baro}} - z_{k}$.
  - Cập nhật trạng thái:
    $$z_{k} \leftarrow z_{k} + K_1 \cdot \tilde{z}$$
    $$v_{z, k} \leftarrow v_{z, k} + K_2 \cdot \tilde{z}$$
    $$a_{\text{bias}} \leftarrow a_{\text{bias}} - K_3 \cdot \tilde{z}$$
- [ ] **Xác định các hệ số Gain theo tần số tự nhiên $\omega_0$:**
  $$K_1 = 3 \omega_0, \quad K_2 = 3 \omega_0^2, \quad K_3 = \omega_0^3$$
  Với $\omega_0 \approx 1.5\text{ rad/s}$ (hằng số thời gian $\tau \approx 0.67\text{s}$), đảm bảo bộ lọc hội tụ mượt mà, không overshoot và triệt tiêu trôi bias gia tốc kế.

#### 5.3. Khóa hiệu ứng mặt đất qua Land Detector
- [ ] Không phụ thuộc vào độ cao ước lượng $z < 0.5\text{m}$.
- [ ] Land Detector dựa vào trạng thái: Ga thấp (Throttle $< 15\%$), vận tốc leo $|v_z| < 0.15\text{m/s}$ trong 0.5 giây.
- [ ] Khi Land Detector tích cực: Tạm thời tăng phương sai nhiễu đo Baro (giảm $K_1$ xuống 5 lần) để chống nảy máy bay.

---

### MỤC LỚN 6: ƯỚC LƯỢNG VỊ TRÍ & VẬN TỐC NGANG (HORIZONTAL POSITION ESTIMATION)

#### 6.1. Xử lý tọa độ GPS: Độc quyền `int32_t` $10^{-7\circ}$ chống mất độ chính xác
- [ ] Giữ nguyên kinh độ $\text{Lon}$, vĩ độ $\text{Lat}$ dưới dạng số nguyên `int32_t` (đơn vị $10^{-7}$ độ, độ phân giải $\sim 1\text{ cm}$).
- [ ] Khóa tọa độ Home: $\text{Lat}_0, \text{Lon}_0, \text{Alt}_0$ khi GPS đạt 3D Lock (HDOP $< 1.5$, số vệ tinh $\ge 8$).
- [ ] **Chuyển đổi sai lệch vị trí sang mét phẳng NED:**
  $$\Delta \text{lat} = (\text{Lat} - \text{Lat}_0) \cdot 10^{-7}$$
  $$\Delta \text{lon} = (\text{Lon} - \text{Lon}_0) \cdot 10^{-7}$$
  $$x_{\text{North}} = \Delta \text{lat} \cdot \frac{\pi}{180} \cdot R_{\text{earth}} \quad (\text{đổi sang float32 mét})$$
  $$y_{\text{East}} = \Delta \text{lon} \cdot \frac{\pi}{180} \cdot R_{\text{earth}} \cdot \cos(\text{Lat}_0) \quad (\text{đổi sang float32 mét})$$

#### 6.2. Bộ lọc quán tính ngang & Bộ đệm trễ bù pha GPS (Delay Matching)
- [ ] **Vector trạng thái ngang:** $\mathbf{x}_{\text{horiz}} = [x, y, v_x, v_y, a_{\text{bias\_x}}, a_{\text{bias\_y}}]^T$.
- [ ] **Ring Buffer bù trễ GPS:** Lưu trữ 250ms trạng thái quán tính gần nhất. Khi gói tin GPS 5Hz tới kèm timestamp $t_{\text{gps}}$, tìm mẫu trong Ring Buffer tương ứng tại thời điểm đó để tính sai lệch vị trí và vận tốc $\tilde{\mathbf{p}} = \mathbf{p}_{\text{gps}} - \mathbf{p}_{\text{hist}}$.
- [ ] **Cổng kiểm tra chất lượng GPS (GPS Innovation Gate):** Nếu $\|\tilde{\mathbf{p}}\| > 3.0\text{m}$ hoặc $\text{HDOP} > 2.0$, loại bỏ bản đo GPS để chống nhảy vị trí (GPS Glitch).

#### 6.3. Giới hạn Dead Reckoning & Chiến lược Failsafe khi mất GPS
- [ ] Cảnh báo thực tế: Lệch nghiêng góc $1^\circ$ sinh sai số gia tốc ngang $0.17\text{ m/s}^2$, sau 10 giây tích phân sẽ trôi dạt $> 8\text{ mét}$.
- [ ] **Quy tắc an toàn tuyệt đối:**
  - Dead Reckoning chỉ được duy trì tối đa trong **2.0 đến 3.0 giây** để vượt qua các vùng mất sóng tạm thời.
  - Khi mất GPS quá 3.0 giây: Hệ thống **TỰ ĐỘNG CHUYỂN SANG CHẾ ĐỘ ALT-HOLD HOẶC TỰ HẠ CÁNH (LAND)**.
  - **TUYỆT ĐỐI CẤM** tự kích hoạt chế độ Return-to-Home (RTH) khi không còn tín hiệu định vị vệ tinh đáng tin cậy!

---

### MỤC LỚN 7: BẢO VỆ AN TOÀN ĐỘNG HỌC, GHI LOG & ĐỒNG BỘ TELEMETRY

#### 7.1. Ghi Log tốc độ cao phân tích rung động (High-Rate Blackbox Logging)
- [ ] Ghi dữ liệu Gyro thô và Gyro sau lọc ở tần số **1000 Hz** trong các chuyến bay đầu tiên ở Cột mốc 1 để trích xuất file `.BIN` phân tích FFT tần số rung cánh quạt và tinh chỉnh bộ lọc Notch.

#### 7.2. Đồng bộ Telemetry GCS hiệu quả
- [ ] Gửi gói tin Quaternion $\mathbf{q}$ và trạng thái bay qua UART Telemetry ở tần số **25 Hz - 30 Hz** (tiết kiệm băng thông radio 57600 baud, không bị nghẽn buffer).
- [ ] Trạm mặt đất `aero-rust-gcs` sử dụng nội suy tuyến tính góc (Slerp / Lerp) để vẽ mô hình 3D và chân trời nhân tạo PFD mượt mà ở **60 FPS**.

---

## 🔬 6. BỘ TIÊU CHÍ NGHIỆM THU ĐO KIỂM THỰC TẾ (BENCHMARKS & ACCEPTANCE CRITERIA)

| Hạng mục kiểm tra | Phương pháp đo kiểm | Tiêu chí đạt chuẩn (Pass) |
|---|---|---|
| **Thời gian tính toán AHRS** | Đo chu kỳ clock Cortex-M4F bằng ARM DWT register | $\le 2000$ cycles ($< 12\mu s$ tại 168MHz, tức $< 1.2\%$ CPU @ 1kHz) |
| **Trôi góc Yaw khi đứng yên** | Đặt FC trên bàn phẳng yên tĩnh trong 10 phút | Trôi góc $< 1.0^\circ/\text{phút}$ |
| **Góc Roll/Pitch khi nghiêng tĩnh** | Đo đối chiếu với thước nivo điện tử góc nghiêng $30^\circ, 45^\circ$ | Sai số góc $< 0.8^\circ$ |
| **Khóa trọng lực khi lượn cua** | Quay FC trên bàn xoay hoặc lắc dao động nhanh | Không bị trôi góc chân trời quá $3^\circ$ |
| **Trôi độ cao tĩnh (Baro + Accel Z)**| Đặt FC yên trên bàn trong 5 phút | Độ cao trôi dạt $< \pm 0.15\text{m}$, vận tốc $v_z < \pm 0.05\text{m/s}$ |
| **Đáp ứng nấc thang độ cao** | Nhấc nhanh FC lên cao $1.0\text{m}$ bằng tay | Độ cao bám tức thì, trễ $< 0.1\text{s}$, overshoot $< 5\%$ |
| **Khử rung chấn (Vibration Rejection)** | Cho động cơ quay không tải $50\% - 100\%$ ga | Tín hiệu Gyro lọc sạch răng cưa, RMS rung chấn $< 0.05\text{ rad/s}$ |
| **Chống ép kiểu double ngầm** | Biên dịch với cờ `-Wdouble-promotion -Werror` | 0 cảnh báo ép kiểu double |
