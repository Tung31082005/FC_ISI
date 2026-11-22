# FC_ISI - Flight Controller Autonomous Firmware & System Integration

[![Build Status](https://img.shields.io/badge/Build-Passing-brightgreen.svg)]()
[![Platform](https://img.shields.io/badge/Hardware-Pixhawk%202.4.8%20(FMUv3)-blue.svg)]()
[![RTOS](https://img.shields.io/badge/RTOS-ChibiOS%2021.11.x-orange.svg)]()
[![MCU](https://img.shields.io/badge/MCU-STM32F427VIT6%20168MHz-red.svg)]()

Dự án nghiên cứu, thiết kế phần cứng và phát triển ngăn xếp phần mềm điều khiển bay thời gian thực từ đầu (From Scratch) cho máy bay không người lái (UAV Multi-rotor). Dự án hướng tới việc làm chủ toàn diện từ tầng kiến trúc RTOS, xử lý tín hiệu cảm biến MEMS, thuật toán ước lượng trạng thái bay không gian 3D (AHRS Quaternion), bộ điều khiển PID phân tầng (Cascaded PID) cho đến kết nối trạm mặt đất GCS và máy tính nhúng đồng hành (Companion Computer ROS 2).

---

## 🏗️ Kiến Trúc Hệ Thống 5 Tầng

Hệ thống được thiết kế theo mô hình phân tầng chặt chẽ, tối ưu hóa độ trễ thời gian thực và cách ly hoàn toàn giữa tầng điều khiển lõi với tầng ứng dụng:

```text
┌────────────────────────────────────────────────────────────────────────┐
│ 5. TẦNG TRUYỀN THÔNG & TỰ HÀNH (Telemetry & Autonomy)                  │
│    - Giao thức MAVLink 2.0 kết nối QGroundControl qua USB / TELEM1     │
│    - Giao tiếp máy tính đồng hành ROS 2 (Offboard setpoints >= 10Hz)   │
├────────────────────────────────────────────────────────────────────────┤
│ 4. TẦNG ĐIỀU KHIỂN & ĐỘNG LỰC HỌC (Flight Control & Mixer)             │
│    - Bộ điều khiển góc nghiêng (Angle Loop: P/PID)                     │
│    - Bộ điều khiển tốc độ góc (Rate Loop: Cascaded PID @ 400Hz)        │
│    - Ma trận trộn ga Quad-X & Driver xuất xung PWM/DShot AUX 1-4       │
├────────────────────────────────────────────────────────────────────────┤
│ 3. TẦNG LỌC SỐ & ƯỚC LƯỢNG TRẠNG THÁI (Filtering & AHRS)               │
│    - Bộ lọc thông thấp PT1 / Biquad khử rung động cơ                   │
│    - Thuật toán ước lượng góc nghiêng Mahony AHRS Quaternion 4D        │
│    - Bộ lọc Kalman (Extended Kalman Filter) ước lượng độ cao z, vz     │
├────────────────────────────────────────────────────────────────────────┤
│ 2. TẦNG DRIVER PHẦN CỨNG CẢM BIẾN (Sensor Drivers)                    │
│    - Driver SPI1 DMA đọc IMU MPU-6000 (Gyro + Accel @ 1000Hz)          │
│    - Driver Barometer MS5611 (Áp suất khí quyển / Độ cao)              │
│    - Driver I2C La bàn số (Magnetometer HMC5883 / IST8310)             │
├════════════════════════════════════════════════════════════════════════┤
│ 1. TẦNG NỀN TẢNG RTOS & PHẦN CỨNG (Base RTOS & BSP) [HOÀN THÀNH]       │
│    - Nhân RTOS ChibiOS/RT 21.11.x (Preemptive Scheduler, độ trễ < 1us)│
│    - Clock Tree STM32F427: HSE 24MHz -> SYSCLK 168MHz, 48MHz USB FS   │
│    - Bảo vệ phần cứng Silicon Errata ES0206 (Tắt Flash Prefetch Buffer)│
│    - Linker offset 0x08004000 tương thích PX4 Bootloader v5            │
│    - Cổng USB CDC-ACM ảo (COM Port) nhận diện tức thì và tự động reset │
│    - Đèn chẩn đoán FMU B/E (PE12, Open-Drain) chớp tắt nhịp tim 1Hz    │
└────────────────────────────────────────────────────────────────────────┘
```

---

## ⚙️ Khai Báo Chi Tiết Phần Cứng Mục Tiêu: Pixhawk 2.4.8 (FMUv3)

> 📘 **Tài liệu đặc tả phần cứng toàn diện:** Xem chi tiết kiến trúc Dual-MCU, hệ thống nguồn LTC4417 và danh mục vật tư UAV tại [HARDWARE.md](file:///d:/Project/UAV/Flight-Controller/HARDWARE.md).

Dưới đây là bảng phân bổ phần cứng toàn diện trên bo mạch Pixhawk 2.4.8 (chuẩn phần cứng mã nguồn mở FMUv2/v3). Mọi ngoại vi đều được quản lý theo mô hình phân tầng chặt chẽ:

| STT | Thành phần phần cứng | Chip / Giao tiếp | Chân STM32F427 & Bus | Trạng thái triển khai | Chức năng trong hệ thống bay |
| :---: | :--- | :--- | :--- | :---: | :--- |
| **1** | **Vi điều khiển chính (Main MCU)** | **STM32F427VIT6** | 168MHz SYSCLK, 2MB Flash, 256KB RAM | ✅ **HOÀN THÀNH** | Trái tim xử lý toàn bộ nhân RTOS ChibiOS, thuật toán ước lượng và điều khiển bay. |
| **2** | **Bộ dao động thạch anh** | Crystal HSE | **24.000 MHz** (OSC_IN / OSC_OUT) | ✅ **HOÀN THÀNH** | $M=24, N=336, P=2, Q=7 \implies 168\text{MHz}$ Core, $48\text{MHz}$ USB OTG FS chính xác tuyệt đối. |
| **3** | **Đèn nhịp tim FMU B/E** | LED Đỏ B/E | `PE12` (Open-Drain, Active-LOW) | ✅ **HOÀN THÀNH** | Luồng `BlinkerThread` độc lập chớp nhịp tim 1Hz giám sát bộ lập lịch scheduler RTOS. |
| **4** | **Cổng ảo USB Telemetry** | USB CDC-ACM | `PA11` (DM), `PA12` (DP), `PA9` (VBUS) | ✅ **HOÀN THÀNH** | Giao tiếp nạp firmware, theo dõi Serial Monitor thời gian thực và kết nối QGroundControl. |
| **5** | **Đèn thông báo trạng thái** | Toshiba **TCA62724FMG** | **I2C2**: `PB10` (SCL), `PB11` (SDA) | ✅ **HOÀN THÀNH** | Luồng độc lập 50Hz hiển thị trạng thái bay: Booting, Calibrating, Disarmed, Armed, Failsafe. |
| **6** | **Cảm biến IMU chính** | InvenSense **MPU-6000** | **SPI1**: `PC2` (CS), `PD15` (EXTI15 DRDY) | ✅ **HOÀN THÀNH** | Luồng `FastSensorThread` 1000Hz (16-bit Gyro + Accel), đồng bộ ngắt phần cứng, bù bias tĩnh. |
| **7** | **Cảm biến khí áp kế** | MEAS **MS5607 / MS5611** | **SPI1**: `PD7` (CS) | ✅ **HOÀN THÀNH** | Luồng `AltitudeThread` 50Hz, tự động nhận diện die, bù nhiệt bậc 2 (64-bit), chuẩn Layer 2 xuất dữ liệu vật lý SI thô. |
| **8** | **La bàn số (Compass/Mag)** | iSentek **IST8310** | **I2C2**: `PB10` (SCL), `PB11` (SDA) - Địa chỉ `0x0E` | ✅ **HOÀN THÀNH** | Driver thuần Layer 2, xác thực WAI 0x10, lọc 16x AVGCNTL, bù xoay ROTATION_YAW_180, xuất vector từ trường Gauss. (LSM303D DNP không hàn trên bo clone). |
| **9** | **Nguồn cấp cảm biến 3.3V** | MOSFET Power Rail Switch | `PE3` (`LINE_VDD_3V3_SENSORS_EN`) | ✅ **HOÀN THÀNH** | Đóng/ngắt nguồn 3.3V cảm biến, tự động Power-cycle reset chống treo bus khi khởi động. |
| **10** | **Con quay hồi chuyển phụ** | ST **L3GD20H** | **SPI1**: `PC13` (CS), `PD14` (DRDY) | ⚠️ **DNP (Không hàn)** | Đã hoàn thành driver chuẩn PX4/ST (hỗ trợ Plug & Play). Thực nghiệm xác nhận clone không hàn chip (C13 trả về 0xFF, pin toggle OK). Hệ thống chuẩn hóa Single-IMU (MPU-6000 @ 1000Hz). |
| **11** | **Cảm biến Accel/Mag phụ** | ST **LSM303D** | **SPI1**: `PC15` (CS), `PE5` (Mag DRDY), `PE4` (Acc DRDY) | ⚠️ **DNP (Không hàn)** | Đã xác thực thực nghiệm: Bo mạch clone không hàn linh kiện (C15 trả về 0xFF). Chức năng Mag do IST8310 đảm nhiệm. |
| **12** | **Khe thẻ nhớ MicroSD** | **MicroSD Card Slot** | **SDIO (4-bit DMA @ 24MHz)**: `PC8` (D0), `PC9` (D1), `PC10` (D2), `PC11` (D3), `PC12` (CK), `PD2` (CMD) | ✅ **HOÀN THÀNH** | Đã xác thực thực nghiệm: FatFS mount thẻ 4GB/32GB, hệ thống Blackbox Logger phi đồng bộ qua Lock-free Ring Buffer FIFO 16KB và `LoggerThread` 50Hz (`logger.h/.c`) kèm công cụ trích xuất CSV `tools/parse_blackbox.py`. |
| **13** | **Cổng động cơ AUX OUT 1-4** | ESC PWM / DShot | **TIM1**: `PE14` (CH1), `PE13` (CH2), `PE11` (CH3), `PE9` (CH4) | ✅ **HOÀN THÀNH** | Lái trực tiếp bởi FMU qua bộ định thời phần cứng TIM1 tần số 400Hz, độ phân giải 1µs, độ trễ bằng 0, tích hợp lệnh test động cơ CLI `aux_test`. |
| **14** | **Cổng động cơ AUX OUT 5-6** | ESC PWM / Gimbal | **TIM4**: `PD13` (CH2), `PD14` (CH3) | ✅ **HOÀN THÀNH** | Kênh mở rộng trực tiếp từ FMU cho Gimbal camera, Servo cánh tà hoặc Motor 5-6 tần số 400Hz. |
| **15** | **Chip phụ PX4IO & MAIN OUT** | **STM32F100C8T6** | **USART6**: `PC6` (TX), `PC7` (RX) @ **1.5 Mbps** | ✅ **HOÀN THÀNH** | Giao tiếp nhị phân tốc độ cao với chip phụ IO: kiểm soát 8 cổng MAIN OUT 1-8, nút an toàn Safety Switch, đọc áp ray Servo và cơ chế Failsafe Hardware Override. |
| **16** | **Kênh thu sóng điều khiển** | Cổng **RC IN** | Chân timer/UART trên STM32F100 (SBUS Inverter / PPM / DSM) | ⏳ *Sắp kích hoạt* | Nhận lệnh điều khiển của phi công từ tay cầm phát sóng TX gửi qua USART6 vào FMU. |
| **17** | **Cảm biến nguồn & Pin** | Cổng **POWER (6-pin)** | `PA2` (ADC123_IN2 - Áp Pin), `PA3` (ADC123_IN3 - Dòng Pin) | ⏳ *Chưa khai báo* | Đo điện áp (V) và dòng tiêu thụ (A) của khối pin LiPo, kích hoạt tính năng an toàn hạ cánh khẩn cấp. |
| **18** | **Bộ nhớ tham số FRAM** | Ramtron **FM25V02A** | **SPI2**: `PB13` (SCK), `PB14` (MISO), `PB15` (MOSI), `PD10` (CS) | ✅ **HOÀN THÀNH** | Đã hoàn thành driver FM25V02A (32KB) và hệ thống quản lý tham số `param_mgr` bảo vệ CRC32: tự động đếm boot counter, lưu/đọc cấu hình Calib & PID gains. |
| **19** | **Cổng Telemetry 1 (GCS)** | Cổng **TELEM1** | **USART2**: `PD5` (TX), `PD6` (RX), `PD3` (CTS), `PD4` (RTS) | ⏳ *Chưa khai báo* | Truyền nhận gói tin MAVLink 2.0 không dây tầm xa với QGroundControl / Mission Planner. |
| **20** | **Cổng Telemetry 2 (OSD)** | Cổng **TELEM2** | **USART3**: `PD8` (TX), `PD9` (RX), `PD11` (CTS), `PD12` (RTS) | ⏳ *Chưa khai báo* | Kết nối màn hình OSD truyền hình ảnh FPV hoặc máy tính nhúng đồng hành (Companion Computer). |
| **21** | **Cổng định vị vệ tinh GPS** | Cổng **GPS** | **UART4**: `PA0` (TX), `PA1` (RX) | ⏳ *Chưa khai báo* | Kết nối module GPS/GNSS ngoài (U-blox Neo-M8N / M9N) để định vị tọa độ vệ tinh toàn cầu. |
| **22** | **Còi báo hiệu & Nút an toàn** | **Buzzer & Safety Switch** | Quản lý bởi STM32F100 (PX4IO) & `PA15` (TIM2_CH1) | ⏳ *Đang tích hợp* | Phát âm thanh bíp cảnh báo Arming/Failsafe và nút bấm kích hoạt an toàn cơ học trước khi cất cánh. |

---

## 🖥️ Kiến Trúc Hệ Thống Kép (Dual-MCU Architecture) & Sơ Đồ Chân Điều Khiển

Bo mạch **Pixhawk 2.4.8** sử dụng kiến trúc phân tầng 2 vi điều khiển (Dual-MCU) nhằm phân lập triệt để giữa **Bộ não tính toán bay (FMU)** và **Vệ sĩ an toàn phần cứng (PX4IO)**:

```mermaid
flowchart TD
    subgraph SENSORS ["DÀN CẢM BIẾN & LƯU TRỮ (FMU BẮT BUỘC)"]
        direction TB
        MPU["MPU-6000 (IMU 1kHz)<br>SPI1: PC2 (CS)"]
        BARO["MS5611 (Baro 50Hz)<br>SPI1: PD7 (CS)"]
        MAG["IST8310 (Mag 10Hz)<br>I2C2: PB10/11"]
        FRAM["FM25V02A (FRAM 32KB)<br>SPI2: PD10, PB13-15"]
        SD["MicroSD (FatFS DMA)<br>SDIO: PC8-12, PD2"]
    end

    subgraph FMU ["CHÍP CHÍNH: STM32F427VIT6 (FMU - 168MHz)"]
        direction TB
        F_CPU["ARM Cortex-M4F (168MHz)<br>ChibiOS 21.11.x RTOS"]
        F_ALGO["Ước lượng Mahony AHRS (400Hz)<br>Cascaded PID (400Hz)<br>Blackbox Logger (50Hz)"]
        
        subgraph F_TIMERS ["Bộ Định Thời Phần Cứng"]
            T1["TIM1 Hardware PWM (400Hz)"]
            T4["TIM4 Hardware PWM (400Hz)"]
        end
    end

    subgraph INTERCONNECT ["BUS NỘI BỘ TỐC ĐỘ CAO (1.5 Mbps)"]
        UART_BUS["USART6 (FMU) <═══════> USART (PX4IO)<br>PC6 (TX) ───────────────> RX<br>PC7 (RX) <─────────────── TX<br>Giao thức: PX4IO Binary Register Protocol (CRC8)"]
    end

    subgraph PX4IO ["CHÍP PHỤ: STM32F100C8T6 (PX4IO - 24MHz)"]
        direction TB
        IO_CPU["ARM Cortex-M3 (24MHz)<br>Vệ Sĩ An Toàn / Fail-safe Logic"]
        IO_LOGIC["Bộ đếm Heartbeat Timeout<br>Chuyển mạch MUX Hardware Override"]
        IO_TIM["Bộ định thời PWM nội bộ"]
    end

    subgraph OUTPUT_AUX ["CỤM CỔNG AUX OUT (1 - 6)"]
        AUX1["AUX 1: PE14 (TIM1_CH4) -> ESC 1"]
        AUX2["AUX 2: PE13 (TIM1_CH3) -> ESC 2"]
        AUX3["AUX 3: PE11 (TIM1_CH2) -> ESC 3"]
        AUX4["AUX 4: PE9  (TIM1_CH1) -> ESC 4"]
        AUX5["AUX 5: PD13 (TIM4_CH2) -> Gimbal / Servo"]
        AUX6["AUX 6: PD14 (TIM4_CH3) -> Payload / Motor 6"]
    end

    subgraph OUTPUT_MAIN ["CỤM CỔNG MAIN OUT (1 - 8)"]
        M18["MAIN OUT 1 - 8 (Header 3x8)<br>Điều khiển bởi PX4IO Timers<br>(PWM 50Hz - 400Hz)"]
    end

    subgraph IO_PERIPHERALS ["NGOẠI VI AN TOÀN NGOÀI"]
        RC["Cổng RC IN (Header 3-pin)<br>SBUS (Inverter) / PPM / DSM"]
        SAFETY["Nút An Toàn (Safety Switch)<br>+ Đèn LED báo động"]
        BUZZ["Còi Báo Động (Buzzer)"]
        VSERVO["Cảm biến đo áp Ray Servo (ADC)"]
    end

    %% Connections
    SENSORS ==> FMU
    F_CPU --- F_ALGO
    F_ALGO --> F_TIMERS
    T1 --> AUX1 & AUX2 & AUX3 & AUX4
    T4 --> AUX5 & AUX6

    FMU <===> INTERCONNECT <===> PX4IO
    
    IO_LOGIC --> IO_TIM
    IO_TIM --> M18

    RC ==> PX4IO
    SAFETY <==> PX4IO
    BUZZ <== PX4IO
    VSERVO --> PX4IO
```

### 1. Bảng Phân Bổ Chân Điều Khiển Chi Tiết

| Nhóm chức năng | Tên chân / Cổng | Chân STM32F427 (FMU) | Chân STM32F100 (PX4IO) | Cơ chế & Đặc tính kỹ thuật |
| :--- | :--- | :---: | :---: | :--- |
| **Bus liên kết nội bộ** | **USART6_TX** | `PC6` (Alternate 8) | Chân RX của F100 | FMU gửi lệnh PWM, lệnh đổi cờ ARM/DISARM sang F100 ($1.5\text{ Mbps}$). |
| | **USART6_RX** | `PC7` (Alternate 8) | Chân TX của F100 | F100 gửi lại dữ liệu tay cầm RC, trạng thái nút Safety, điện áp ray Servo. |
| **Cụm cổng AUX OUT**<br>*(Lái trực tiếp bởi F427)* | **AUX OUT 1** | `PE14` (TIM1_CH4) | *Không kết nối* | Xuất xung động cơ Motor 1 (PWM 400Hz / DShot, độ phân giải $1\mu\text{s}$, độ trễ 0ns). |
| | **AUX OUT 2** | `PE13` (TIM1_CH3) | *Không kết nối* | Xuất xung động cơ Motor 2 (PWM 400Hz / DShot). |
| | **AUX OUT 3** | `PE11` (TIM1_CH2) | *Không kết nối* | Xuất xung động cơ Motor 3 (PWM 400Hz / DShot). |
| | **AUX OUT 4** | `PE9` (TIM1_CH1) | *Không kết nối* | Xuất xung động cơ Motor 4 (PWM 400Hz / DShot). |
| | **AUX OUT 5** | `PD13` (TIM4_CH2) | *Không kết nối* | Kênh mở rộng cho Gimbal camera hoặc Servo cánh tà. |
| | **AUX OUT 6** | `PD14` (TIM4_CH3) | *Không kết nối* | Kênh mở rộng cho Motor 5–6 hoặc cơ cấu nhả hàng tự động. |
| **Cụm cổng MAIN OUT**<br>*(Lái qua PX4IO)* | **MAIN OUT 1 – 8** | *Không kết nối* | Chân Timer của F100 | 8 cổng Header 3x8 xuất xung điều khiển ESC/Servo tiêu chuẩn qua thanh ghi `PX4IO_PAGE_DIRECT_PWM`. |
| **Ngoại vi an toàn** | **Cổng RC IN** | *Không kết nối* | Chân Timer/UART F100 | Nhận tín hiệu điều khiển SBUS (qua mạch Inverter), PPM hoặc DSM. |
| | **Nút Safety Switch** | *Không kết nối* | GPIO Input F100 | Nút bấm vật lý ngoài vỏ (giữ 1s để chuyển trạng thái khóa SAFE sang ARM). |
| | **Đèn Safety LED** | *Không kết nối* | GPIO Output F100 | Báo trạng thái an toàn: Nháy chậm (Khóa), Sáng liên tục (Đã mở khóa). |
| | **Còi Buzzer** | *Không kết nối* | GPIO / Timer F100 | Phát âm thanh giai điệu khởi động, cảnh báo pin yếu, mất sóng RC. |

---

### 2. Sơ Đồ Cắm Động Cơ Khung Quad-X (Cắm Vào Cổng AUX OUT 1-4)

Nhìn máy bay từ **trên xuống**, đầu máy bay hướng về **phía trước** theo mũi tên trên nắp vỏ Pixhawk:

```text
         PHÍA TRƯỚC (ĐẦU UAV)
              ▲
              │
    [Motor 3]   [Motor 1]
     (CW - Thuận) (CCW - Nghịch)
          \       /
           \  ▲  /
            \ │ /
             [FC]
            /   \
           /     \
          /       \
    [Motor 2]   [Motor 4]
    (CCW - Nghịch) (CW - Thuận)
              │
         PHÍA SAU (ĐUÔI UAV)
```

- **Motor 1 (Front-Right):** Cắm vào **AUX 1** (`PE14`) — Quay ngược chiều kim đồng hồ (**CCW**).
- **Motor 2 (Rear-Left):** Cắm vào **AUX 2** (`PE13`) — Quay ngược chiều kim đồng hồ (**CCW**).
- **Motor 3 (Front-Left):** Cắm vào **AUX 3** (`PE11`) — Quay thuận chiều kim đồng hồ (**CW**).
- **Motor 4 (Rear-Right):** Cắm vào **AUX 4** (`PE9`) — Quay thuận chiều kim đồng hồ (**CW**).

---

### 3. Cơ Chế Ứng Phó Khi Vi Điều Khiển Bị Treo (Fail-Safe & Recovery)

1. **Bảo vệ mất tín hiệu từ phía ESC (Signal Loss Timeout):**
   - Nếu chip chính STM32F427 bị treo, chân GPIO sẽ đứng yên ở mức tĩnh.
   - Sau **$20\text{ms} - 50\text{ms}$** không thấy có xung PWM hợp lệ mới, ESC sẽ **tự động ngắt điện động cơ (Motor Cut-off)** chống kẹt ga mất kiểm soát.
2. **Cơ chế phần cứng Hardware Override của chip phụ PX4IO:**
   - Nếu dùng cổng MAIN OUT: Khi mất Heartbeat từ FMU quá $50\text{ms}$, chip phụ STM32F100 sẽ tự động ngắt kết nối với FMU và chuyển quyền lái trực tiếp từ **RC IN $\rightarrow$ MAIN OUT** (vô cùng giá trị để lượn hạ cánh khẩn cấp đối với máy bay Cánh Bằng Fixed-Wing).
3. **Cơ chế tự cứu của Firmware (Hardware Independent Watchdog - IWDG):**
   - Bộ định thời độc lập **IWDG** chạy bằng dao động nội $32\text{kHz}$. Nếu hệ điều hành RTOS bị treo quá $50\text{ms}$ không kịp xóa cờ watchdog $\rightarrow$ IWDG sẽ **cưỡng chế Reset phần cứng toàn bộ bo mạch ngay lập tức**.
   - Nhân **ChibiOS 21.11** khởi động siêu tốc trong **$10\text{ms} - 15\text{ms}$**, tự động nhận diện chế độ **Warm Boot trên không**, nạp ngay thông số Calib từ chip FRAM và phục hồi quyền điều khiển bay trước khi máy bay kịp mất độ cao.

---

## 📁 Cấu Trúc Thư Mục Dự Án

```text
Flight-Controller/
├── chibios/                 # Mã nguồn nhân RTOS ChibiOS 21.11.x (Kernel + HAL + Ports)
├── firmware/                # Mã nguồn firmware điều khiển bay
│   ├── board/               # Định nghĩa ánh xạ chân phần cứng (board.h, board.c, board.mk)
│   ├── cfg/                 # File cấu hình hệ thống (chconf.h, halconf.h, mcuconf.h)
│   ├── ld/                  # Linker script nạp qua PX4 Bootloader (pixhawk_fmuv3.ld)
│   ├── src/                 # Mã nguồn ứng dụng điều khiển chính
│   │   ├── main.c           # Vòng lặp điều khiển, luồng Blinker và luồng Telemetry
│   │   ├── usbcfg.c/.h      # Driver cấu hình USB CDC-ACM Virtual COM Port
│   │   └── ...              # (Các driver cảm biến và thuật toán đang phát triển)
│   └── Makefile             # Makefile chuẩn ChibiOS tích hợp GCC 9.3 & LTO
├── tools/                   # Bộ công cụ nạp và đóng gói firmware
│   ├── make_px4.py          # Đóng gói binary .bin thành file chuẩn .px4 (Board ID: 9)
│   ├── px4_uploader.py      # Tiện ích giao tiếp với Bootloader Pixhawk để flash ROM
│   └── test_serial_bidirectional.py # Script Python kiểm tra đọc/ghi cổng COM
├── docs/                    # Tài liệu lý thuyết, công thức toán học và báo cáo nghiên cứu
├── scripts/                 # Các script Python mô phỏng thuật toán (Quaternion, PID, Mahony)
├── build.bat                # Script 1-click: Tự động biên dịch và đóng gói .px4
├── upload.bat               # Script 1-click: Tự động quét cổng COM và nạp firmware
├── AGENTS.md                # Bộ nhớ bối cảnh dự án (Codebase Memory)
└── README.md                # Tài liệu tổng quan dự án
```

---

## 🚀 Hướng Dẫn Cài Đặt & Biên Dịch (Quick Start)

### Yêu Cầu Môi Trường (Prerequisites)
1. **Toolchain biên dịch:** GNU Arm Embedded Toolchain 9-2020-q2-update (GCC 9.3.1).
2. **Công cụ Build:** GNU Make và tiện ích Unix shell (có sẵn trong Git for Windows: `C:\Program Files\Git\usr\bin`).
3. **Môi trường Python:** Python 3.8+ (kèm thư viện `pyserial`).

### 1. Biên dịch Firmware (1-Click Build)
Chạy script tự động tại thư mục gốc của dự án:
```cmd
build.bat
```
*Script sẽ tự động gọi `make -j4` biên dịch toàn bộ ChibiOS và ứng dụng, sau đó đóng gói file `build/Pixhawk_ChibiOS.bin` thành file nạp chuẩn **`firmware/build/Pixhawk_ChibiOS.px4`**.*

### 2. Nạp Firmware lên Bo Mạch Pixhawk 2.4.8 (1-Click Upload)
Cắm cáp Micro-USB nối bo Pixhawk với máy tính, sau đó chạy:
```cmd
upload.bat
```
*Script sẽ tự động tìm kiếm cổng COM của Bootloader và nạp đè firmware vào đúng địa chỉ Flash `0x08004000`.*

### 3. Kiểm Tra Hoạt Động Của Bo Mạch
1. **Quan sát phần cứng:** Đèn **FMU B/E** (gần vi điều khiển) sẽ nhấp nháy đều đặn nhịp 1 giây (500ms sáng / 500ms tắt).
2. **Kiểm tra cổng COM ảo:** Mở bất kỳ phần mềm Serial Monitor (hoặc chạy `tools/test_serial_bidirectional.py`) tại tốc độ `115200 baud`. Bo mạch sẽ liên tục truyền dữ liệu:
   ```text
   [PIXHAWK CHIBIOS] Heartbeat #1 | Uptime: 1000 ms
   [PIXHAWK CHIBIOS] Heartbeat #2 | Uptime: 2000 ms
   ```

---

## 🌿 Cấu Trúc Các Nhánh Git (Branching Strategy)

- **`main`**: Nhánh phát hành ổn định (Release Branch).
- **`base_chibios`**: Nhánh móng chuẩn RTOS (Baseline ChibiOS 21.11.x). Đóng băng làm mốc tham chiếu ổn định tuyệt đối về Clock, Bootloader, USB CDC và Task Blinker.
- **`base_dev`** *(Nhánh hiện tại)*: Nhánh phát triển tính năng tích cực. Chứa toàn bộ lộ trình phát triển driver cảm biến, thuật toán ước lượng góc bay và vòng lặp PID.

---

## 🗺️ Lộ Trình Phát Triển Tiếp Theo (Roadmap)

- [x] **Giai đoạn 0: Nền tảng RTOS & BSP:** Thiết lập ChibiOS 21.11.x, HSE 24MHz, bảo vệ Silicon Errata ES0206, PX4 Bootloader v5, USB CDC-ACM Virtual COM.
- [x] **Giai đoạn 1: Subsystem Thông Báo:** Driver LED RGB Toshiba TCA62724FMG (I2C2 DMA, luồng độc lập 50Hz, POST Red-Green-Blue, Cyan Breathing).
- [x] **Giai đoạn 2: IMU Lõi 1000Hz:** Driver SPI1 MPU-6000 (10.5MHz DMA, ngắt phần cứng EXTI15 DRDY `PD15`, đồng hồ 1µs DWT `hrt_micros`, tự động khôi phục bus).
- [x] **Giai đoạn 3: Khí Áp Kế 50Hz:** Driver SPI1 MS5607 / MS5611 (`PD7` CS, AN520 CRC4, bù nhiệt bậc 2 64-bit, tự động nhận diện die, luồng `AltitudeThread` 50Hz, lọc trung vị Median 5-tap).
- [x] **Giai đoạn 4: Bộ Nhớ, Logging & Driver Động Cơ:**
  - [x] La bàn số **IST8310** (I2C2 @ 10Hz, địa chỉ `0x0E`, bù xoay `ROTATION_YAW_180`).
  - [x] Xác thực phần cứng DNP: ST L3GD20H & LSM303D không hàn trên bo clone, chuẩn hóa Single-IMU MPU-6000.
  - [x] Ghi hộp đen nhật ký bay **MicroSD Card** (SDIO 4-bit DMA @ 24MHz + FatFS FAT32 + Ring Buffer FIFO 16KB `logger.h/.c`).
  - [x] Quản lý tham số vĩnh cửu **FRAM FM25V02A** (SPI2 @ 10.5MHz + mã hóa toàn vẹn CRC32 `param_mgr.h/.c`).
  - [x] Driver động cơ trực tiếp **PWM AUX OUT 1-6** (TIM1 & TIM4 @ 400Hz, độ trễ 0ns, lệnh CLI `aux_test`).
  - [x] Driver giao tiếp chip phụ **PX4IO & MAIN OUT 1-8** (USART6 @ 1.5 Mbps, đọc nút an toàn Safety Switch và áp ray Servo).
- [ ] **Giai đoạn 5: Tầng Thu Sóng & Đo Nguồn Pin:**
  - [ ] Driver thu sóng tay điều khiển **RC IN** (SBUS / CRSF / PPM).
  - [ ] Cảm biến nguồn & Pin **Battery Monitor** (ADC123 đo V và A).
- [ ] **Giai đoạn 6: Tầng Ước Lượng Trạng Thái (State Estimation):**
  - [ ] Thuật toán ước lượng góc nghiêng **Mahony AHRS Quaternion 4D** (@ 400Hz).
  - [ ] Bộ lọc Kalman mở rộng hợp nhất độ cao **Inertial Altitude Estimator EKF** (kết hợp Accel Z @ 1000Hz + Baro @ 50Hz).
- [ ] **Giai đoạn 7: Bộ Điều Khiển Phân Tầng (Flight Control):**
  - [ ] Bộ điều khiển góc nghiêng (Angle Loop P/PID) & Tốc độ góc (Rate Loop Cascaded PID @ 400Hz).
  - [ ] Ma trận trộn ga **Quad-X Motor Mixer**.
- [ ] **Giai đoạn 8: Truyền Thông & Tự Hành (Telemetry & Autonomy):**
  - [ ] Giao thức **MAVLink 2.0** không dây qua TELEM1 / TELEM2 kết nối QGroundControl.
  - [ ] Giao tiếp Companion Computer ROS 2 qua chế độ Offboard.

---

## 📄 Bản Quyền & Giấy Phép (License)
Dự án được phát hành dưới giấy phép **GPLv3 / Apache 2.0** tương thích với các thành phần của ChibiOS và PX4 Bootloader.
