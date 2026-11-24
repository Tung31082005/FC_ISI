# LỘ TRÌNH QUY HOẠCH CHI TIẾT TẦNG 3: STATE ESTIMATION & SENSOR FUSION
> **Dự án:** Flight-Controller (Pixhawk 2.4.8 STM32F427VIT6 Cortex-M4F 168MHz + ChibiOS RTOS)  
> **Mục tiêu cốt lõi:** Tái tạo vector trạng thái động học UAV $\mathbf{x}(t)$ thời gian thực chính xác, mượt mà, không giật trễ, an toàn tuyệt đối, tải CPU $< 5\%$.

---

## 🏛️ 1. PHÂN TÍCH KIẾN TRÚC: MAHONY AHRS VS. PX4 FULL EKF2

### 1.1. Tại sao PX4 EKF2 (24 trạng thái) không phù hợp cho STM32F427?
Trong ngăn xếp PX4 nguyên bản, mô đun `ekf2` chạy bộ lọc Kalman mở rộng (Extended Kalman Filter) ước lượng đồng thời 24 biến trạng thái (Attitude, Velocity, Position, Gyro Bias, Accel Bias, Mag Bias, Wind Velocity). Tuy nhiên trên vi điều khiển STM32F427:
1. **Phần cứng FPU Single-Precision (32-bit):** Cortex-M4F chỉ hỗ trợ phần cứng dấu phẩy động 32-bit. Khi đảo ma trận hiệp phương sai sai số $\mathbf{P}_{24 \times 24}$ liên tục ở tần số cao, sai số làm tròn số học (numerical round-off error) tích tụ nhanh chóng, dẫn đến ma trận $\mathbf{P}$ mất tính xác định dương (loss of positive-definiteness), gây sụp đổ số học (covariance explosion) hoặc phân kỳ Kalman Filter.
2. **Chiếm dụng tài nguyên CPU cao (25% - 38%):** Tính toán nhân ma trận kích thước lớn ngốn hàng chục ngàn chu kỳ lệnh, làm tăng jitter và độ trễ ngắt của các luồng quan trọng khác (như Motor Mixer, Fast Sensor SPI DMA).
3. **Độ trễ pha (Phase Lag):** Thuật toán EKF2 cồng kềnh tạo độ trễ pha lớn hơn ($\ge 10\text{ ms}$), làm giảm dải tần phản xạ của vòng điều khiển góc nghiêng và hạn chế khả năng nâng hệ số PID Rate.

### 1.2. Giải pháp Kiến trúc Tối ưu: Mahony AHRS (SO(3)) + 3-State Inertial Altitude Filter
- **Tải CPU siêu nhẹ ($< 2.5\%$):** Thuật toán Mahony AHRS hoạt động trên không gian nhóm quay đặc biệt $\text{SO}(3)$ bằng phép quay Quaternion trực tiếp, không cần nhân ma trận kích thước lớn hay nghịch đảo ma trận.
- **Không bao giờ bị phân kỳ ma trận (Zero Covariance Divergence):** Không có ma trận hiệp phương sai $\mathbf{P}$, hoàn toàn miễn nhiễm với lỗi mất xác định dương.
- **Độ trễ pha cực thấp ($\le 2.5\text{ ms}$ @ 400Hz):** Phản xạ tức thì theo chuyển động cơ học của máy bay, cho phép đẩy hệ số góc $P_{\text{rate}}$ của động cơ lên mức tối đa mà không gây tự kích dao động.
- **Phân tầng độc lập (Modular Decoupling):** Ước lượng tư thế góc (Attitude) độc lập với ước lượng độ cao (Altitude) và vị trí (Position). Khi mất GPS hay lỗi Baro, góc thăng bằng (Roll/Pitch) vẫn giữ vững 100%, bảo đảm máy bay không bao giờ bị lật úp.

---

## 🧭 2. CHIẾN LƯỢC THỰC CHIẾN: 4 CỘT MỐC BAY THỬ NGHIỆM (FLYABLE MILESTONES)

Toàn bộ 7 Mục Lớn kỹ thuật được xâu chuỗi thành **4 Cột Mốc Bay Thử Nghiệm** khép kín, cho phép kiểm chứng thực tế từng bước:

```
┌────────────────────────────────────────────────────────────────────────┐
│ CỘT MỐC 1: BAY CHẾ ĐỘ ACRO / RATE (Thủ công nhào lộn FPV)               │
│ • Hoàn thành: Mục 1 (Toán Quaternion) + Mục 2 (Lọc PT1/Biquad cho Gyro) │
│ • Kiểm chứng: Cầm bo mạch lắc trên tay, đồ thị Rate p, q, r trên GCS   │
│   phản xạ tức thì, mịn màng, không còn nhiễu răng cưa động cơ.         │
└────────────────────────────────────────────────────────────────────────┘
                                 │
                                 ▼
┌────────────────────────────────────────────────────────────────────────┐
│ CỘT MỐC 2: BAY CHẾ ĐỘ ANGLE / STABILIZE (Tự cân bằng khi nhả cần lái)   │
│ • Hoàn thành: Mục 3 (Mahony AHRS 400Hz) + Mục 4 (La bàn khóa hướng)    │
│ • Kiểm chứng: Màn hình Artificial Horizon PFD trên GCS nghiêng chuẩn   │
│   từng độ theo bo mạch thật; lượn cua không bị tụt góc chân trời.       │
└────────────────────────────────────────────────────────────────────────┘
                                 │
                                 ▼
┌────────────────────────────────────────────────────────────────────────┐
│ CỘT MỐC 3: BAY CHẾ ĐỘ ALTITUDE HOLD (Tự động giữ độ cao)               │
│ • Hoàn thành: Mục 5 (Khử trọng lực + 3-State Baro/Accel Z)             │
│ • Kiểm chứng: Nâng hạ bo mạch bằng tay, GCS báo độ cao z và vận tốc vz │
│   mượt mà, không bị trễ, không bị xung gai khi thổi gió vào Baro.      │
└────────────────────────────────────────────────────────────────────────┘
                                 │
                                 ▼
┌────────────────────────────────────────────────────────────────────────┐
│ CỘT MỐC 4: BAY CHẾ ĐỘ POSITION HOLD & RETURN-TO-HOME (Tự hành ngoài trời)│
│ • Hoàn thành: Mục 6 (GPS NED) + Mục 7 (Failsafe & Clipping Safety)     │
│ • Kiểm chứng: Drone tự treo một chỗ ngoài trời dù có gió thổi.          │
└────────────────────────────────────────────────────────────────────────┘
```

---

## ⚠️ 3. NĂM BẪY VẬT LÝ THỰC TẾ & CHIẾN LƯỢC PHÒNG VỆ

| STT | Hiện tượng vật lý | Hậu quả nếu không xử lý | Giải pháp kỹ thuật bảo vệ |
|---|---|---|---|
| **1** | **Gia tốc hướng tâm (Centripetal Accel)** | Khi drone cua gắt, lực ly tâm làm vector gia tốc tổng hợp lệch khỏi phương thẳng đứng Trái Đất $\rightarrow$ Mahony tưởng nhầm trọng lực nghiêng, kéo tụt góc chân trời khiến drone cắm đầu xuống đất. | **Cổng kiểm tra độ lớn gia tốc (Accel Magnitude Gate):** Nếu $|\|\mathbf{a}\| - 1.0\text{g}| > 0.15\text{g}$, tạm ngắt sửa góc bằng Accel, tin 100% vào tích phân con quay Gyro. |
| **2** | **Từ trường cảm ứng động cơ (CompassMot)** | Khi thốc ga 100%, dòng xả pin $30\text{A} - 80\text{A}$ qua dây dẫn sinh từ trường xoáy lệch la bàn $10^\circ - 30^\circ$, gây hiện tượng bay xoắn ốc Toilet-Bowl. | **Bù dòng động cơ (CompassMot):** Đo dòng tiêu thụ từ `battery.c`, trừ trực tiếp từ trường cảm ứng $\mathbf{m}_{\text{comp}} = \mathbf{m}_{\text{raw}} - \mathbf{K}_{\text{mot}} \cdot I_{\text{batt}}$. |
| **3** | **Lệch pha thời gian GPS (Sensor Latency)** | GPS xuất dữ liệu trễ $100\text{ ms} - 200\text{ ms}$ so với IMU ($1\text{ ms}$). Nếu lấy vị trí GPS cập nhật trực tiếp vào trạng thái hiện tại sẽ gây giật và phân kỳ vận tốc. | **Bộ đệm trễ quán tính (Delayed Observation Ring Buffer):** Lưu lại lịch sử quán tính $200\text{ ms}$ gần nhất, tua ngược trạng thái về đúng thời điểm vệ tinh đo để tính sai số Kalman. |
| **4** | **Hiệu ứng mặt đất (Ground Effect)** | Khi hạ cánh cách đất $< 50\text{cm}$, luồng gió cánh quạt đập đất dội ngược vào buồng khí áp kế tạo áp suất cao giả tạo $\rightarrow$ Baro báo drone "tụt sâu", FC tự bơm ga làm nảy tưng tưng. | **Khóa hiệu ứng mặt đất (Ground Effect Suppression):** Khi nhận diện ga nhỏ và độ cao $< 0.5\text{m}$, ngắt hiệu chỉnh Baro, dùng gia tốc kế Z thuần túy để tiếp đất êm dịu. |
| **5** | **Cắt ngọn sóng chấn động (Clipping & SRE)** | Cánh quạt mẻ gây rung vượt ngưỡng $\pm 16\text{g}$ làm cảm biến bão hòa, sóng sin bị cắt đỉnh cụt đáy sinh sai số chỉnh lưu (Sensor Rectification Error) tạo gia tốc ảo hút drone vút lên trời. | **Giám sát Clipping & RMS Rung chấn:** Đếm số lần bão hòa $\pm 16\text{g}$; nếu vượt ngưỡng cảnh báo rung đỏ và ngắt tích phân gia tốc để chuyển sang hạ cánh khẩn cấp. |

---

## 📦 4. BẢN ĐỒ 7 MỤC LỚN TRIỂN KHAI CHI TIẾT

### MỤC LỚN 1: TOÁN HỌC & CƠ SỞ ĐẠI SỐ (`firmware/src/math/`)
*Mục tiêu: Xây dựng thư viện số học nhúng siêu nhẹ, zero-heap, tối ưu hóa phần cứng Cortex-M4 FPU.*

#### 1.1. Thư viện Quaternion 4 chiều (`quaternion.h/.c`)
- [ ] **Định nghĩa kiểu dữ liệu:** Struct `quaternion_t` gồm 4 thành phần thực $[q_0, q_1, q_2, q_3]^T$ (chuẩn Hamilton $q_0$ là scalar).
- [ ] **Phép nhân Quaternion:** $\mathbf{q}_a \otimes \mathbf{q}_b$ (biểu diễn hai phép quay nối tiếp).
- [ ] **Chuẩn hóa Quaternion:** $\mathbf{q} \leftarrow \mathbf{q} / \|\mathbf{q}\|$ chống trôi dạt số học sau mỗi chu kỳ tích phân.
- [ ] **Chuyển đổi Quaternion $\leftrightarrow$ Góc Euler:**
  - Trích xuất: $\text{Roll } \phi$, $\text{Pitch } \theta$, $\text{Yaw } \psi$.
  - Bẫy ngưỡng an toàn triệt tiêu góc chết Gimbal Lock tại $\theta = \pm 90^\circ$.
- [ ] **Ma trận quay DCM (Direction Cosine Matrix):**
  $$\mathbf{R}(\mathbf{q}) = \begin{bmatrix}
  q_0^2 + q_1^2 - q_2^2 - q_3^2 & 2(q_1 q_2 - q_0 q_3) & 2(q_1 q_3 + q_0 q_2) \\
  2(q_1 q_2 + q_0 q_3) & q_0^2 - q_1^2 + q_2^2 - q_3^2 & 2(q_2 q_3 - q_0 q_1) \\
  2(q_1 q_3 - q_0 q_2) & 2(q_2 q_3 + q_0 q_1) & q_0^2 - q_1^2 - q_2^2 + q_3^2
  \end{bmatrix}$$
- [ ] **Biến đổi vector không gian:** $\mathbf{v}_{\text{NED}} = \mathbf{R}(\mathbf{q}) \cdot \mathbf{v}_{\text{Body}}$ và $\mathbf{v}_{\text{Body}} = \mathbf{R}^T(\mathbf{q}) \cdot \mathbf{v}_{\text{NED}}$.

#### 1.2. Thư viện Số Học Nhanh (`fast_math.h/.c`)
- [ ] **Fast Inverse Square Root:** Thuật toán tính $1/\sqrt{x}$ bằng bit manipulation kết hợp 1 vòng lặp Newton-Raphson, giảm thời gian chuẩn hóa vector từ 14 chu kỳ clock xuống còn 4 chu kỳ.
- [ ] **Fast Atan2:** Xấp xỉ lượng giác tính góc hướng la bàn với độ sai lệch $< 0.05^\circ$.
- [ ] **Nghiệm thu:** Viết script kiểm thử unit test độc lập so sánh với `math.h`, sai số $< 10^{-5}$.

---

### MỤC LỚN 2: BỘ LỌC TÍN HIỆU CẢM BIẾN TIỀN XỬ LÝ (`firmware/src/filters/`)
*Mục tiêu: Làm sạch tín hiệu trước khi đưa vào thuật toán dung hợp, loại bỏ 100% rung chấn cánh quạt mà không làm trễ pha bộ điều khiển PID.*

#### 2.1. Bộ lọc thông thấp quán tính bậc 1 (`filter_pt1.h/.c`)
- [ ] Áp dụng cho Gyro và Accel thô từ MPU-6000 @ 1000Hz.
- [ ] Công thức: $y[k] = y[k-1] + \alpha (x[k] - y[k-1])$ với $\alpha = \frac{2\pi f_c \Delta t}{1 + 2\pi f_c \Delta t}$.
- [ ] Tần số cắt khuyến nghị: $f_c = 40\text{ Hz} - 60\text{ Hz}$.

#### 2.2. Bộ lọc thông thấp bậc 2 Butterworth (`filter_biquad.h/.c`)
- [ ] Độ dốc suy giảm $12\text{ dB/octave}$ tại dải tần cao.
- [ ] Cấu trúc Direct Form II chống tràn số FPU 32-bit.
- [ ] Triệt tiêu sóng hài cơ học của khung Quad-X khi motor quay tối đa.

#### 2.3. Bộ lọc khoét rãnh (`filter_notch.h/.c`)
- [ ] Cấu hình rãnh triệt tiêu hẹp tại đúng dải tần quay cánh quạt $120\text{ Hz} - 220\text{ Hz}$.
- [ ] Độ sâu suy giảm $\ge 20\text{ dB}$ tại tần số rung nhưng giữ nguyên pha ở dải dưới $30\text{ Hz}$.

#### 2.4. Bộ lọc trung vị (`filter_median.h/.c`)
- [ ] Cửa sổ trượt kích thước $N=5$ dành riêng cho áp suất Khí áp kế MS5611.
- [ ] Sắp xếp lấy giá trị trung vị, gạt bỏ 100% xung gai áp suất đột ngột do gió cuộn cánh quạt.

---

### MỤC LỚN 3: ƯỚC LƯỢNG TƯ THẾ GÓC BAY (ATTITUDE AHRS - `firmware/src/estimation/ahrs/`)
*Tần số thực thi: **400 Hz** (Chu kỳ 2.5 ms, HIGHPRIO). Chịu trách nhiệm giữ thăng bằng máy bay.*

#### 3.1. Thuật toán cốt lõi Mahony AHRS (`mahony_ahrs.h/.c`)
- [ ] **Dự báo (Predict):** Tích phân con quay hồi chuyển $\mathbf{\omega}_{\text{gyro}}$ theo Quaternion ở chu kỳ $dt = 2.5\text{ ms}$.
- [ ] **Hiệu chỉnh trọng lực từ Accel (Correction):**
  - Tính vector trọng lực lý thuyết: $\mathbf{v} = \mathbf{R}^T(\mathbf{q}) \cdot [0, 0, 1]^T$.
  - Tính vector sai số góc: $\mathbf{e}_a = \mathbf{a}_{\text{norm}} \times \mathbf{v}$.
- [ ] **Vòng lặp điều khiển PI bù trôi con quay:**
  $$\mathbf{\omega}_{\text{corrected}} = \mathbf{\omega}_{\text{gyro}} + K_p \mathbf{e} + K_i \int \mathbf{e} dt$$
  Triệt tiêu hoàn toàn trôi dạt góc nghiêng theo thời gian (gyro drift).
- [ ] **Tích phân cập nhật Quaternion:**
  $$\mathbf{q}_{k} = \mathbf{q}_{k-1} + \frac{1}{2} \mathbf{q}_{k-1} \otimes \begin{bmatrix} 0 \\ \mathbf{\omega}_{\text{corrected}} \end{bmatrix} \Delta t$$
  $$\mathbf{q}_{k} \leftarrow \frac{\mathbf{q}_{k}}{\|\mathbf{q}_{k}\|}$$

#### 3.2. Cổng khóa trọng lực khi lượn cua (Centripetal Accel Gate)
- [ ] Kiểm tra điều kiện: Nếu $|\|\mathbf{a}_{\text{measured}}\| - 1.0\text{g}| > 0.15\text{g}$, tạm thời **ngắt sửa góc bằng Accel**, chỉ tin 100% Gyro để chống hiện tượng cắm đầu khi lượn cua.

#### 3.3. Module Snapshot Nguyên Tử (`ahrs_interface.h`)
- [ ] Cung cấp hàm `ahrs_get_state(ahrs_state_t *out)` không khóa (lock-free) để Tầng 4 PID và luồng Telemetry lấy dữ liệu tư thế mà không bị tranh chấp dữ liệu.

---

### MỤC LỚN 4: LA BÀN SỐ & HƯỚNG BAY (COMPASS & HEADING FUSION)
*Khóa cứng hướng Bắc địa lý, không bị lệch khi tăng ga và tích hợp chuẩn tham số QGC.*

#### 4.1. Tích hợp từ trường vào Mahony Yaw
- [ ] Chuyển vector từ trường sang mặt phẳng ngang: $\mathbf{h} = \mathbf{R}(\mathbf{q}) \cdot \mathbf{m}_{\text{body}}$.
- [ ] Vector tham chiếu chuẩn chỉ có thành phần Bắc và Dưới: $\mathbf{b} = [\sqrt{h_x^2 + h_y^2}, 0, h_z]^T$.
- [ ] Vector từ trường dự kiến theo thân máy: $\mathbf{w} = \mathbf{R}^T(\mathbf{q}) \cdot \mathbf{b}$.
- [ ] Tính sai số góc Yaw: $\mathbf{e}_m = \mathbf{m}_{\text{norm}} \times \mathbf{w}$ và đưa vào vòng lặp PI của Mahony.

#### 4.2. Bù góc từ thiên tự động (Magnetic Declination)
- [ ] Tự động cộng góc lệch giữa Bắc từ tính và Bắc thực dựa trên tọa độ GPS (World Magnetic Model).

#### 4.3. Bù dòng điện động cơ (CompassMot)
- [ ] Đọc dòng điện pin từ `battery.c`, tính toán bù trừ từ trường cảm ứng:
  $$\mathbf{m}_{\text{comp}} = \mathbf{m}_{\text{raw}} - \mathbf{K}_{\text{mot}} \cdot I_{\text{batt}}$$
- [ ] Đảm bảo khi thốc ga 100%, góc chỉ la bàn không bị nhảy lệch $10^\circ - 30^\circ$.

#### 4.4. Phát hiện dị thường từ tính (Mag Anomaly Rejection)
- [ ] Khi độ lớn từ trường lệch $> 25\%$ (do bay gần sắt thép), tự ngắt la bàn và chuyển sang giữ hướng bằng Gyro thuần túy.

---

### MỤC LỚN 5: ƯỚC LƯỢNG ĐỘ CAO & VẬN TỐC LEO (ALTITUDE ESTIMATION - `firmware/src/estimation/altitude/`)
*Tần số thực thi: **1000 Hz** (Predict theo IMU) + **50 Hz** (Update theo Baro).*

#### 5.1. Khử trọng lực và trích xuất gia tốc thẳng đứng $a_z$
- [ ] Chiếu gia tốc 3 trục thân máy sang trục $Z$ Trái Đất và trừ đi gia tốc trọng trường $g = 9.80665\text{ m/s}^2$:
  $$a_{\text{vertical}} = R_{31} a_x + R_{32} a_y + R_{33} a_z - g$$

#### 5.2. Bộ lọc quán tính hợp nhất 3 trạng thái (3-State Inertial Filter)
- [ ] **Vector trạng thái:** $\mathbf{x} = [z, v_z, a_{\text{bias}}]^T$ (Độ cao, Vận tốc leo, Bias gia tốc kế).
- [ ] **Bước Dự báo (Predict @ 1000 Hz):**
  $$z_{k} = z_{k-1} + v_{z, k-1} \Delta t + \frac{1}{2} (a_{\text{vertical}} - a_{\text{bias}}) \Delta t^2$$
  $$v_{z, k} = v_{z, k-1} + (a_{\text{vertical}} - a_{\text{bias}}) \Delta t$$
- [ ] **Bước Hiệu chỉnh (Update @ 50 Hz):** Tính sai số với độ cao khí áp kế đã lọc trung vị $\tilde{z} = z_{\text{baro}} - z_{k}$:
  $$z_{k} \leftarrow z_{k} + K_1 \cdot \tilde{z}$$
  $$v_{z, k} \leftarrow v_{z, k} + K_2 \cdot \tilde{z}$$
  $$a_{\text{bias}} \leftarrow a_{\text{bias}} - K_3 \cdot \tilde{z}$$

#### 5.3. Khóa hiệu ứng mặt đất khi hạ cánh (Ground Effect Suppression)
- [ ] Nhận biết mặt đất khi ga nhỏ gần chạm đất, tạm ngưng cập nhật Baro để drone không bị nảy tưng tưng (bounce) khi chạm đất.

---

### MỤC LỚN 6: ƯỚC LƯỢNG VỊ TRÍ & VẬN TỐC NGANG (POSITION ESTIMATION - `firmware/src/estimation/position/`)
*Phục vụ cho các chế độ bay tự hành Position Hold và Return-to-Home.*

#### 6.1. Chuyển đổi tọa độ Địa lý WGS84 sang Phẳng NED
- [ ] Khóa tọa độ Home (Lat0, Lon0, Alt0) khi GPS đạt 3D Lock.
- [ ] Tính vị trí khoảng cách $x_{\text{North}}, y_{\text{East}}$ bằng mét theo bán kính Trái Đất cục bộ.

#### 6.2. Bộ đệm bù trễ pha thời gian GPS (Delay Buffer Matching)
- [ ] Ring buffer lưu lại trạng thái quán tính $150\text{ ms}$ gần nhất để ghép đúng thời điểm đo thực tế của vệ tinh.

#### 6.3. Chế độ định vị suy đoán khi mất GPS (Dead Reckoning)
- [ ] Tự động duy trì vị trí bằng tích phân vận tốc quán tính cuối cùng có hệ số suy giảm lực cản khi mất tín hiệu vệ tinh.

---

### MỤC LỚN 7: BẢO VỆ AN TOÀN ĐỘNG HỌC & ĐỒNG BỘ GCS (SAFETY & GCS TELEMETRY)
*Giám sát rủi ro số học và hiển thị trực quan 3D lên trạm mặt đất.*

#### 7.1. Giám sát rung chấn & Chống cắt ngọn (Clipping Detection)
- [ ] Đếm số lần gia tốc kế chạm trần $\pm 16\text{g}$ (Clipping Count).
- [ ] Tính năng lượng rung chấn Vibration RMS để cảnh báo cánh quạt mẻ hoặc lỏng ốc motor.

#### 7.2. Đồng bộ hóa với Aero-Rust GCS
- [ ] Đóng gói dữ liệu Quaternion $\mathbf{q} = [q_0, q_1, q_2, q_3]$ vào chuỗi telemetry thời gian thực.
- [ ] Đồng bộ trực tiếp với màn hình Artificial Horizon PFD và mô hình Drone 3D trên GCS ở tần số 60 FPS mượt mà.

---

## 📋 5. NGUYÊN TẮC LẬP TRÌNH BẮT BUỘC (CODE CONVENTIONS & CONSTRAINTS)
1. **Zero-Heap Allocation:** Tuyệt đối không dùng `malloc`, `free`, `calloc` trong bất kỳ hàm ước lượng nào. Tất cả cấu trúc dữ liệu được cấp phát tĩnh tại thời điểm biên dịch.
2. **Single-Precision Float Consistency:** Tất cả các hằng số số thực trong mã nguồn C phải có hậu tố `f` (ví dụ: `1.0f`, `0.5f`, `9.80665f`). Tuyệt đối không viết số thực trần (`1.0`) vì trình biên dịch GCC sẽ sinh mã chuyển đổi double mềm làm chậm CPU gấp 10 lần.
3. **Lock-Free State Snapshot:** Dữ liệu ước lượng xuất ra các luồng tiêu thụ (PID, Telemetry, Logger) phải thông qua cơ chế snapshot nguyên tử (Atomic Copy hoặc Double-Buffering), không dùng Mutex khóa luồng để tránh đảo ngược mức ưu tiên (Priority Inversion).
4. **Git Branching Policy:** Tạo nhánh tính năng riêng biệt `feat/layer3_math_and_filters` từ `base_dev`. Chỉ merge vào `base_dev` khi đã vượt qua các bài kiểm tra thực nghiệm và biên dịch thành công 0 cảnh báo.
