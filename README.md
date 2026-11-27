# FC_ISI - Flight Controller Autonomous Firmware & System Integration

[![Build Status](https://img.shields.io/badge/Build-Passing-brightgreen.svg)]()
[![Platform](https://img.shields.io/badge/Hardware-Pixhawk%202.4.8%20(FMUv3)-blue.svg)]()
[![RTOS](https://img.shields.io/badge/RTOS-ChibiOS%2021.11.x-orange.svg)]()
[![MCU](https://img.shields.io/badge/MCU-STM32F427VIT6%20168MHz-red.svg)]()
[![Architecture](https://img.shields.io/badge/Architecture-5--Layer%20Clean%20Design-purple.svg)]()
[![License](https://img.shields.io/badge/License-GPLv3%20%2F%20Apache%202.0-yellow.svg)]()

Dự án nghiên cứu, thiết kế phần cứng và phát triển ngăn xếp phần mềm điều khiển bay thời gian thực từ đầu (**From Scratch**) cho máy bay không người lái (UAV Multi-rotor). Dự án hướng tới việc làm chủ toàn diện từ tầng kiến trúc RTOS tiền định (Deterministic Real-Time OS), xử lý tín hiệu cảm biến MEMS tốc độ cao, thuật toán ước lượng trạng thái bay không gian 3D (AHRS Quaternion 4D), bộ điều khiển PID phân tầng (Cascaded PID @ 400Hz) cho đến cơ chế an toàn bay công nghiệp (Industrial Safety Supervisor) và truyền thông trạm mặt đất GCS/Companion Computer ROS 2.

---

## 📑 Mục Lục
1. [Kiến Trúc Hệ Thống 5 Tầng](#-kiến-trúc-hệ-thống-5-tầng)
2. [Bảng Phân Bổ Ngoại Vi Phần Cứng Bo Mạch Pixhawk 2.4.8](#-bảng-phân-bổ-ngoại-vi-phần-cứng-bo-mạch-pixhawk-248)
3. [Kiến Trúc Hệ Thống Kép (Dual-MCU Architecture) & Sơ Đồ Động Cơ](#-kiến-trúc-hệ-thống-kép-dual-mcu-architecture--sơ-đồ-động-cơ)
4. [Cấu Trúc Thư Mục Dự Án](#-cấu-trúc-thư-mục-dự-án)
5. [Hướng Dẫn Cài Đặt & Bắt Đầu Cho Cộng Tác Viên (Quick Start)](#-hướng-dẫn-cài-đặt--bắt-đầu-cho-cộng-tác-viên-quick-start)
6. [Hệ Thống Lệnh Mini-CLI Qua Cổng USB CDC](#-hệ-thống-lệnh-mini-cli-qua-cổng-usb-cdc)
7. [Ghi Hộp Đen Nhật Ký Bay & Phân Tích (Blackbox Logging)](#-ghi-hộp-đen-nhật-ký-bay--phân-tích-blackbox-logging)
8. [Quy Chuẩn Đóng Góp & Phát Triển (Collaboration & Git Workflow)](#-quy-chuẩn-đóng-góp--phát-triển-collaboration--git-workflow)
9. [Lộ Trình Phát Triển Dự Án (Roadmap)](#-lộ-trình-phát-triển-dự-án-roadmap)

---

## 🏗️ Kiến Trúc Hệ Thống 5 Tầng

Hệ thống được thiết kế theo mô hình 5 tầng phân lập nghiêm ngặt (**5-Layer Clean Architecture**), triệt tiêu sự phụ thuộc vòng, tối ưu hóa độ trễ tính toán thời gian thực và đảm bảo tính an toàn tối đa cho UAV:

```text
┌────────────────────────────────────────────────────────────────────────┐
│ 5. TẦNG GIÁM SÁT AN TOÀN, TRUYỀN THÔNG & TỰ HÀNH (Safety & Comms)      │
│    - Giám sát an toàn & Arming Supervisor (safety.h/.c - 5 Pre-Arm)    │
│    - Mini-CLI Shell điều khiển qua USB CDC (cli.h/.c)                  │
│    - Truyền thông Telemetry kép (TELEM1 SD2, TELEM2 SD3, USB CDC)      │
│    - Giao thức MAVLink 2.0 & Kết nối Companion Computer ROS 2          │
├────────────────────────────────────────────────────────────────────────┤
│ 4. TẦNG ĐIỀU KHIỂN & ĐỘNG LỰC HỌC (Flight Control & Mixer)             │
│    - Bộ điều khiển góc nghiêng (Angle Loop: P/PID)                     │
│    - Bộ điều khiển tốc độ góc (Rate Loop: Cascaded PID @ 400Hz)        │
│    - Ma trận trộn ga Quad-X & Driver xuất xung PWM/DShot AUX 1-6       │
├────────────────────────────────────────────────────────────────────────┤
│ 3. TẦNG LỌC SỐ & ƯỚC LƯỢNG TRẠNG THÁI (Filtering & Estimation)         │
│    - Bộ lọc thông thấp PT1 / Biquad khử rung cơ học cánh quạt          │
│    - Thuật toán ước lượng tư thế bay Mahony AHRS Quaternion 4D         │
│    - Hợp nhất độ cao Baro + Accel Z qua Kalman Filter (Inertial Alt)   │
├────────────────────────────────────────────────────────────────────────┤
│ 2. TẦNG DRIVER PHẦN CỨNG NGOẠI VI (Hardware Drivers)                   │
│    - IMU MPU-6000 @ 1000Hz (SPI1 DMA, EXTI15 DRDY, DWT 1us)            │
│    - Khí áp kế MS5611 / MS5607 @ 50Hz (SPI1, bù nhiệt 64-bit bậc 2)    │
│    - La bàn số IST8310 @ 10Hz (I2C2, bù xoay YAW 180)                  │
│    - Định vị vệ tinh GPS/GNSS @ 5Hz (UART4 SD4: U-blox UBX + NMEA)     │
│    - Giám sát Pin LiPo & Nguồn điện (ADC1 DMA2, bảo vệ LTC4417)        │
│    - Kênh thu sóng điều khiển RC Input (PX4IO USART6: 16 kênh RC)      │
│    - Còi báo Piezo Buzzer & Giai điệu UAV (TIM2_CH1 PWM @ 1MHz, PA15)  │
│    - Ghi thẻ nhớ MicroSD FatFS (SDIO 4-bit DMA) + Ring Buffer 16KB     │
│    - Lưu trữ tham số vĩnh cửu FRAM FM25V02A 32KB (SPI2 DMA, CRC32)     │
│    - Giao tiếp chip phụ an toàn PX4IO (USART6 @ 1.5 Mbps)              │
│    - Điều khiển động cơ trực tiếp PWM AUX OUT 1-6 (TIM1 & TIM4)        │
│    - Đèn tín hiệu trạng thái RGB Toshiba TCA62724FMG (I2C2 DMA @ 50Hz) │
├════════════════════════════════════════════════════════════════════════┤
│ 1. TẦNG NỀN TẢNG RTOS & PHẦN CỨNG (Base RTOS & BSP)                    │
│    - Nhân RTOS ChibiOS/RT 21.11.x (Preemptive Scheduler, trễ < 1us)    │
│    - Clock Tree STM32F427: HSE 24MHz -> SYSCLK 168MHz, 48MHz USB FS   │
│    - Bảo vệ phần cứng Silicon Errata ES0206 (Tắt Flash Prefetch Buffer)│
│    - Linker offset 0x08004000 tương thích chuẩn PX4 Bootloader v5      │
│    - System Timer chuyển sang TIM5 32-bit (giải phóng TIM2 cho Buzzer) │
│    - Cổng ảo USB CDC-ACM (OTG1 FS) tự động nhận diện và reset          │
│    - Đèn nhịp tim FMU B/E (PE12, Open-Drain) chớp tắt nhịp 1Hz         │
└────────────────────────────────────────────────────────────────────────┘
```

> **Nguyên tắc bất di dịch của hệ thống:**
> 1. **Phân lập một chiều:** Tầng trên chỉ được gọi Tầng dưới qua API public; Tầng dưới tuyệt đối **KHÔNG** gọi hàm, không `include` header và không phụ thuộc vào dữ liệu của Tầng trên.
> 2. **Zero Dynamic Allocation:** Tuyệt đối không sử dụng `malloc`/`free` hay `new` trong luồng điều khiển bay thời gian thực. Toàn bộ bộ đệm, stack và dữ liệu đều được cấp phát tĩnh (`static`).
> 3. **Non-blocking & Thread-safe:** Mọi luồng chia sẻ tài nguyên đều được bảo vệ bằng Mutex không đệ quy hoặc Lock-free Ring Buffer, không bao giờ để xảy ra kẹt Deadlock.

---

## ⚙️ Bảng Phân Bổ Ngoại Vi Phần Cứng Bo Mạch Pixhawk 2.4.8

> 📘 **Tài liệu đặc tả phần cứng toàn diện:** Xem chi tiết kiến trúc Dual-MCU, hệ thống nguồn LTC4417 và danh mục vật tư UAV tại [HARDWARE.md](file:///d:/Project/UAV/Flight-Controller/HARDWARE.md).

Dưới đây là bảng phân bổ trạng thái của toàn bộ **23 ngoại vi phần cứng** trên bo mạch Pixhawk 2.4.8 (FMUv3):

| STT | Thành phần phần cứng | Chip / Giao tiếp | Chân STM32F427 & Bus | Trạng thái | Chức năng trong hệ thống bay |
| :---: | :--- | :--- | :--- | :---: | :--- |
| **1** | **Vi điều khiển chính (Main MCU)** | **STM32F427VIT6** | 168MHz SYSCLK, 2MB Flash, 256KB RAM | ✅ **HOÀN THÀNH** | Trái tim xử lý toàn bộ nhân RTOS ChibiOS, thuật toán ước lượng và điều khiển bay. |
| **2** | **Bộ dao động thạch anh** | Crystal HSE | **24.000 MHz** (OSC_IN / OSC_OUT) | ✅ **HOÀN THÀNH** | $M=24, N=336, P=2, Q=7 \implies 168\text{MHz}$ Core, $48\text{MHz}$ USB OTG FS chính xác tuyệt đối. |
| **3** | **Đèn nhịp tim FMU B/E** | LED Đỏ B/E | `PE12` (Open-Drain, Active-LOW) | ✅ **HOÀN THÀNH** | Luồng `BlinkerThread` độc lập chớp nhịp tim 1Hz giám sát bộ lập lịch scheduler RTOS. |
| **4** | **Cổng ảo USB Telemetry** | USB CDC-ACM | `PA11` (DM), `PA12` (DP), `PA9` (VBUS) | ✅ **HOÀN THÀNH** | Giao tiếp nạp firmware, CLI Shell, xuất Telemetry và tải log MicroSD. |
| **5** | **Đèn thông báo trạng thái** | Toshiba **TCA62724FMG** | **I2C2**: `PB10` (SCL), `PB11` (SDA) | ✅ **HOÀN THÀNH** | Luồng 50Hz hiển thị trạng thái bay: Booting, Calibrating, Disarmed, Armed, Failsafe. |
| **6** | **Cảm biến IMU chính** | InvenSense **MPU-6000** | **SPI1**: `PC2` (CS), `PD15` (EXTI15 DRDY) | ✅ **HOÀN THÀNH** | Luồng `FastSensorThread` 1000Hz (16-bit Gyro + Accel), ngắt phần cứng, bù bias tĩnh. |
| **7** | **Cảm biến khí áp kế** | MEAS **MS5607 / MS5611** | **SPI1**: `PD7` (CS) | ✅ **HOÀN THÀNH** | Luồng `AltitudeThread` 50Hz, tự động nhận diện die, bù nhiệt bậc 2 (64-bit), xuất áp suất & độ cao thô. |
| **8** | **La bàn số (Compass/Mag)** | iSentek **IST8310** | **I2C2**: `PB10` (SCL), `PB11` (SDA) - Địa chỉ `0x0E` | ✅ **HOÀN THÀNH** | Lấy mẫu 10Hz, lọc trung bình 16x AVGCNTL, bù xoay `ROTATION_YAW_180`, xuất từ trường Gauss. |
| **9** | **Nguồn cấp cảm biến 3.3V** | MOSFET Power Rail Switch | `PE3` (`LINE_VDD_3V3_SENSORS_EN`) | ✅ **HOÀN THÀNH** | Đóng/ngắt nguồn 3.3V cảm biến, tự động Power-cycle reset chống treo bus khi khởi động. |
| **10** | **Con quay hồi chuyển phụ** | ST **L3GD20H** | **SPI1**: `PC13` (CS), `PD14` (DRDY) | ⚠️ **DNP (Không hàn)** | Đã hoàn thành driver chuẩn ST. Bo mạch clone không hàn linh kiện (C13 trả 0xFF). Hệ thống chuẩn hóa Single-IMU. |
| **11** | **Cảm biến Accel/Mag phụ** | ST **LSM303D** | **SPI1**: `PC15` (CS), `PE5`/`PE4` (DRDY) | ⚠️ **DNP (Không hàn)** | Bo mạch clone không hàn linh kiện (C15 trả 0xFF). Chức năng Mag do IST8310 đảm nhiệm. |
| **12** | **Khe thẻ nhớ MicroSD** | **MicroSD Card Slot** | **SDIO (4-bit DMA @ 24MHz)**: `PC8-12`, `PD2` | ✅ **HOÀN THÀNH** | FatFS FAT32 mount thẻ 4GB/32GB, Blackbox Logger phi đồng bộ qua Ring Buffer 16KB và `LoggerThread` 50Hz. |
| **13** | **Cổng động cơ AUX OUT 1-4** | ESC PWM / DShot | **TIM1**: `PE14` (CH1), `PE13` (CH2), `PE11` (CH3), `PE9` (CH4) | ✅ **HOÀN THÀNH** | Lái trực tiếp từ FMU qua TIM1 @ 400Hz, độ phân giải 1µs, trễ pha 0ns, điều khiển động cơ Quad-X. |
| **14** | **Cổng động cơ AUX OUT 5-6** | ESC PWM / Gimbal | **TIM4**: `PD13` (CH2), `PD14` (CH3) | ✅ **HOÀN THÀNH** | Kênh mở rộng trực tiếp từ FMU cho Gimbal camera, Servo cánh tà hoặc Motor 5-6 tần số 400Hz. |
| **15** | **Chip phụ PX4IO & MAIN OUT** | **STM32F100C8T6** | **USART6**: `PC6` (TX), `PC7` (RX) @ **1.5 Mbps** | ✅ **HOÀN THÀNH** | Luồng `PX4IO_Thread` 50Hz giao tiếp nhị phân: 8 cổng MAIN OUT 1-8, nút an toàn, đọc áp ray Servo và Failsafe. |
| **16** | **Kênh thu sóng điều khiển** | Cổng **RC IN** | Chip phụ PX4IO (SBUS / PPM / DSM) | ✅ **HOÀN THÀNH** | Module `rc_input.h/.c` chuẩn hóa 16 kênh stick `[-1.0, 1.0]`, deadband $\pm 20\mu\text{s}$, failsafe timeout 500ms. |
| **17** | **Cảm biến nguồn & Pin** | Cổng **POWER (6-pin)** | `PA2` (Volt ADC1), `PA3` (Curr ADC1), `PB5` (LTC4417) | ✅ **HOÀN THÀNH** | Module `battery.h/.c` tự nhận diện 2S-6S LiPo, tính SoC %, đếm mAh Coulomb, lọc IIR, chống điện áp ảo USB. |
| **18** | **Bộ nhớ tham số FRAM** | Ramtron **FM25V02A** | **SPI2**: `PB13` (SCK), `PB14` (MISO), `PB15` (MOSI), `PD10` (CS) | ✅ **HOÀN THÀNH** | Driver FRAM 32KB và `param_mgr` bảo vệ CRC32: tự động đếm boot counter, lưu/đọc cấu hình Calib & PID gains. |
| **19** | **Cổng Telemetry 1 (GCS)** | Cổng **TELEM1** | **USART2**: `PD5` (TX), `PD6` (RX) @ 57600 bps | ✅ **HOÀN THÀNH** | Cổng UART thuần ChibiOS SD2 truyền nhận telemetry không dây song song USB qua module Radio 3DR/SiK. |
| **20** | **Cổng Telemetry 2 (OSD)** | Cổng **TELEM2** | **USART3**: `PD8` (TX), `PD9` (RX) @ 57600 / 921600 bps | ✅ **HOÀN THÀNH** | Cổng UART thuần ChibiOS SD3 kết nối máy tính nhúng Companion Computer hoặc màn hình hiển thị OSD. |
| **21** | **Cổng định vị vệ tinh GPS** | Cổng **GPS** | **UART4**: `PA0` (TX), `PA1` (RX) @ 38400 / 57600 bps | ✅ **HOÀN THÀNH** | Luồng `GPS_Thread` 5Hz, giải mã kép song song U-blox UBX Binary & NMEA-0183, tự động dò baud rate. |
| **22** | **Còi báo hiệu Piezo Buzzer** | **Piezo Alarm** | `PA15` (TIM2_CH1 PWM @ 1MHz) | ✅ **HOÀN THÀNH** | Luồng `BuzzerThread` bất đồng bộ phát giai điệu UAV (Startup, Armed, Disarmed, Ready, Battery Low, Error). |
| **23** | **Giám sát An Toàn & Arming** | **Safety Supervisor** | Tầng 5 (`firmware/src/safety/safety.h/.c`) | ✅ **HOÀN THÀNH** | Quản lý nút bấm Safety Switch, 5 chốt chặn Pre-Arm, tự động Failsafe khi mất RC, đồng bộ LED & Buzzer. |

---

## 🖥️ Kiến Trúc Hệ Thống Kép (Dual-MCU Architecture) & Sơ Đồ Động Cơ

Bo mạch **Pixhawk 2.4.8** sử dụng kiến trúc phân tầng 2 vi điều khiển (Dual-MCU) nhằm phân lập triệt để giữa **Bộ não tính toán bay (FMU STM32F427)** và **Vệ sĩ an toàn phần cứng (PX4IO STM32F100)**:

```mermaid
flowchart TD
    subgraph SENSORS["CẢM BIẾN & LƯU TRỮ (FMU)"]
        MPU["MPU-6000 (IMU 1kHz - SPI1: PC2)"]
        BARO["MS5611 (Baro 50Hz - SPI1: PD7)"]
        MAG["IST8310 (Mag 10Hz - I2C2: PB10/11)"]
        GPS["GPS Neo-M8N (UART4: PA0/PA1)"]
        BATT["Battery Monitor (ADC1: PA2/PA3, PB5)"]
        FRAM["FM25V02A (FRAM 32KB - SPI2: PD10)"]
        SD["MicroSD (SDIO 4-bit DMA - PC8-12, PD2)"]
    end

    subgraph FMU["BỘ NÃO BAY: STM32F427VIT6 (FMU - 168MHz)"]
        F_CPU["ARM Cortex-M4F (168MHz) - ChibiOS RTOS"]
        F_SAFETY["Safety Supervisor (src/safety/)"]
        F_ALGO["Mahony AHRS & Cascaded PID (400Hz)"]
        T1["TIM1 Hardware PWM (400Hz)"]
        T4["TIM4 Hardware PWM (400Hz)"]
        BUZZ["Buzzer TIM2_CH1 (PA15 PWM)"]
        RGB["RGB LED TCA62724FMG (I2C2)"]
    end

    subgraph INTERCONNECT["BUS NỘI BỘ 1.5 Mbps"]
        UART_BUS["USART6 (PC6 TX / PC7 RX) - Giao thức nhị phân CRC8"]
    end

    subgraph PX4IO["VỆ SĨ AN TOÀN: STM32F100C8T6 (PX4IO - 24MHz)"]
        IO_CPU["ARM Cortex-M3 (24MHz) - Logic An Toàn Độc Lập"]
        IO_TIM["Timers PWM Nội Bộ"]
    end

    subgraph OUTPUT_AUX["CỤM CỔNG AUX OUT (1-6) - LÁI TRỰC TIẾP TỪ FMU"]
        AUX1["AUX 1: PE14 (TIM1_CH4) -> ESC 1 (Front-Right CCW)"]
        AUX2["AUX 2: PE13 (TIM1_CH3) -> ESC 2 (Rear-Left CCW)"]
        AUX3["AUX 3: PE11 (TIM1_CH2) -> ESC 3 (Front-Left CW)"]
        AUX4["AUX 4: PE9  (TIM1_CH1) -> ESC 4 (Rear-Right CW)"]
        AUX5["AUX 5: PD13 (TIM4_CH2) -> Gimbal / Payload"]
        AUX6["AUX 6: PD14 (TIM4_CH3) -> Motor 6 / Servo"]
    end

    subgraph OUTPUT_MAIN["CỤM CỔNG MAIN OUT (1-8) - LÁI QUA PX4IO"]
        M18["MAIN OUT 1-8 (Header 3x8 - PWM 50-400Hz)"]
    end

    subgraph IO_PERIPHERALS["NGOẠI VI AN TOÀN NGOÀI"]
        RC["Cổng RC IN (SBUS / PPM / DSM)"]
        SAFETY_SW["Nút An Toàn Vật Lý (Safety Switch & LED)"]
        VSERVO["Cảm biến đo áp Ray Servo (vservo_mv)"]
    end

    SENSORS --> FMU
    F_CPU --> F_SAFETY
    F_SAFETY --> F_ALGO
    F_SAFETY --> BUZZ
    F_SAFETY --> RGB
    F_ALGO --> T1
    F_ALGO --> T4
    T1 --> AUX1
    T1 --> AUX2
    T1 --> AUX3
    T1 --> AUX4
    T4 --> AUX5
    T4 --> AUX6

    FMU <--> UART_BUS
    UART_BUS <--> PX4IO

    IO_CPU --> IO_TIM
    IO_TIM --> M18

    RC --> PX4IO
    SAFETY_SW <--> PX4IO
    VSERVO --> PX4IO
```

### 1. Sơ Đồ Động Cơ Khung Quad-X (Cắm Vào Cổng AUX OUT 1-4)

Nhìn máy bay từ **trên xuống**, đầu máy bay hướng về **phía trước** theo mũi tên in trên nắp vỏ Pixhawk:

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

### 2. Ba Tầng Phòng Vệ An Toàn Khẩn Cấp (Fail-Safe Defense In Depth)

1. **Bảo vệ ngắt xung ESC (Signal Loss Timeout):**
   - Khi chip chính STM32F427 gặp sự cố, các chân GPIO Timer sẽ đứng yên ở mức tĩnh. Sau **$20\text{ms} - 50\text{ms}$** không thấy có xung PWM hợp lệ, ESC sẽ **tự động cắt điện toàn bộ động cơ (Motor Cut-off)** nhằm triệt tiêu nguy cơ máy bay tự bay mất kiểm soát.
2. **Cơ chế phần cứng Hardware Override của PX4IO:**
   - Nếu điều khiển qua cổng MAIN OUT: Khi mất nhịp tim từ FMU quá **$50\text{ms}$**, chip phụ STM32F100 sẽ tự động ngắt kết nối với FMU và chuyển quyền lái trực tiếp từ **RC IN $\rightarrow$ MAIN OUT** (vô cùng giá trị để lượn hạ cánh khẩn cấp đối với máy bay Cánh Bằng Fixed-Wing).
3. **Cơ chế tự phục hồi phần cứng (Independent Watchdog - IWDG):**
   - Bộ định thời độc lập **IWDG** chạy bằng xung nội $32\text{kHz}$. Nếu hệ điều hành RTOS bị treo quá **$50\text{ms}$** không kịp xóa cờ watchdog $\rightarrow$ IWDG sẽ **cưỡng chế Reset phần cứng toàn bộ bo mạch ngay lập tức**.
   - Nhân **ChibiOS 21.11** khởi động siêu tốc trong **$10\text{ms} - 15\text{ms}$**, tự động nhận diện chế độ **Warm Boot trên không**, nạp ngay thông số Calib từ chip FRAM và phục hồi quyền điều khiển bay.

### 3. Kiểm Định Xung Đột Đa Luồng & An Toàn Bộ Nhớ (Concurrency & Conflict-Free Certification)

Hệ thống đã trải qua kiểm toán an toàn tĩnh chuyên sâu và vượt qua **100% (5/5)** bài kiểm tra mô phỏng đa luồng tải cao trong [`tools/test_concurrency_simulation.py`](file:///d:/Project/UAV/Flight-Controller/tools/test_concurrency_simulation.py):

| Tài nguyên / Ngoại vi | Cơ chế điều phối & Phân bổ phần cứng | Kết quả kiểm định | Bảo đảm an toàn RTOS ChibiOS / Cortex-M4 |
| :--- | :--- | :---: | :--- |
| **Bus SPI1 (Cảm biến)** | MPU-6000 (1000Hz) vs MS5611 (50Hz) @ 10.5MHz | **Jitter $\le 4.50\,\mu\text{s}$** | Giao thức thừa kế độ ưu tiên (Priority Inheritance PIP trên `SPID1.mutex`) nâng mức ưu tiên tạm thời cho MS5611; 0 lần trễ hạn (deadline miss = 0); Bus trống $98.59\%$. |
| **Bus I2C2 (Ngoại vi)** | TCA62724 RGB LED (50Hz) vs IST8310 Mag (50Hz) @ 100kHz | **Độ trễ $\le 0.29\,\text{ms}$** | Tải bus chỉ $5.50\%$ (trống $94.5\%$). Biên độ an toàn so với timeout 10ms đạt **$34.5\times$** (`I2CD2.mutex`). |
| **Bộ điều khiển DMA1** | Stream 2 (I2C2_RX), Stream 3 (SPI2_RX), Stream 4 (SPI2_TX), Stream 7 (I2C2_TX) | **0 Xung đột** | Các luồng phần cứng hoàn toàn độc lập, đối chiếu 100% khớp bảng ST RM0090 Table 43. |
| **Bộ điều khiển DMA2** | Stream 0 (SPI1_RX), Stream 3 (SPI1_TX), Stream 4 (ADC1), Stream 6 (SDIO) | **0 Xung đột** | Triệt tiêu bẫy phần cứng Pixhawk: SDIO trên Stream 6 (tránh đè SPI1_TX trên Stream 3); ADC1 trên Stream 4 (tránh đè SPI1_RX trên Stream 0). |
| **Thứ bậc khóa Mutex** | Cấp 1 (`safety_mutex`) $\rightarrow$ Cấp 2 (`io_mutex`, `rc_mutex`, `battery_mutex`, `pwm_mutex`) | **0 Deadlock** | Đồ thị có hướng không chu trình (Acyclic DAG). Driver cấp dưới tuyệt đối không bao giờ gọi ngược lên cấp trên $\implies$ Triệt tiêu Deadlock về mặt toán học. |
| **Blackbox SPSC FIFO** | Ring Buffer 16KB với con trỏ nguyên tử `ring_head`/`ring_tail` dưới `chSysLock` | **20,000/20,000 pkts** | Đạt tính toàn vẹn 100% khi vòng qua ranh giới 16KB và khi con trỏ 32-bit tràn qua $2^{32}-1 \rightarrow 0$. |
| **Failsafe Mất Sóng RC** | Giám sát ngắt kết nối và chớp tắt tín hiệu RC liên tục (100 chu kỳ Flapping) | **0 Lỗi kích hoạt** | Cắt ga khẩn cấp tức thì. Khi sóng hồi phục, hệ thống **tuyệt đối không tự động Arm lại** nếu phi công không hạ cần ga $\le 10\%$ và gạt lại công tắc. |

---

## 📁 Cấu Trúc Thư Mục Dự Án

```text
Flight-Controller/
├── chibios/                 # Nhân RTOS ChibiOS 21.11.x chính thức (Kernel, HAL, Port STM32F4xx)
├── firmware/                # Mã nguồn firmware điều khiển bay
│   ├── board/               # Định nghĩa phần cứng bo mạch (board.h, board.c, board.mk)
│   ├── cfg/                 # File cấu hình hệ thống (chconf.h, halconf.h, mcuconf.h, ffconf.h)
│   ├── ld/                  # Linker script nạp qua PX4 Bootloader (pixhawk_fmuv3.ld @ 0x08004000)
│   ├── Makefile             # Makefile chuẩn ChibiOS tích hợp GCC 9.3 LTO tối ưu
│   └── src/                 # Mã nguồn ứng dụng điều khiển chính
│       ├── main.c           # Điểm khởi chạy hệ thống, Master Supervisor và khởi tạo các luồng
│       ├── safety/          # TẦNG 5: Giám sát an toàn & Arming Supervisor
│       │   ├── safety.h     # Giao diện quản lý 5 Pre-Arm checks, cờ Arm/Disarm, Failsafe
│       │   └── safety.c     # Xử lý logic an toàn thread-safe với Mutex không đệ quy
│       ├── comms/           # TẦNG 5: Giao diện truyền thông & CLI Shell
│       │   ├── cli.h/.c     # Bộ phân tích lệnh Mini-CLI tương tác thời gian thực qua USB
│       │   └── telemetry.h/.c # Luồng stream telemetry ASCII qua USB, TELEM1 và TELEM2
│       ├── drivers/         # TẦNG 2: Toàn bộ Driver phần cứng ngoại vi
│       │   ├── usbcfg.h/.c  # Driver cổng ảo USB CDC-ACM Virtual COM Port
│       │   ├── mpu6000.h/.c # Driver SPI1 DMA cho IMU MPU-6000 @ 1000Hz
│       │   ├── ms5611.h/.c  # Driver SPI1 cho Barometer MS5611 / MS5607 @ 50Hz
│       │   ├── ist8310.h/.c # Driver I2C2 cho La bàn số iSentek IST8310 @ 10Hz
│       │   ├── l3gd20.h/.c  # Driver SPI1 cho Gyro phụ ST L3GD20H (Hỗ trợ Plug & Play)
│       │   ├── sdcard.h/.c  # Driver SDIO 4-bit DMA + FatFS R0.13c cho MicroSD
│       │   ├── logger.h/.c  # Blackbox Flight Logger 50Hz qua Lock-free Ring Buffer 16KB
│       │   ├── fram.h/.c    # Driver SPI2 DMA cho bộ nhớ tham số FRAM FM25V02A 32KB
│       │   ├── param_mgr.h/.c # Quản lý tham số bay & Calib lưu trên FRAM bảo vệ CRC32
│       │   ├── pwm_aux.h/.c # Driver trực tiếp PWM TIM1/TIM4 cho AUX OUT 1-6 @ 400Hz
│       │   ├── px4io.h/.c   # Driver giao tiếp nhị phân với chip phụ STM32F100 @ 1.5 Mbps
│       │   ├── rc_input.h/.c# Bộ giải mã 16 kênh tay điều khiển RC IN (SBUS/PPM/DSM)
│       │   ├── battery.h/.c # Giám sát điện áp, dòng, SoC và dung lượng Pin LiPo (ADC1 DMA2)
│       │   ├── gps.h/.c     # Driver định vị GPS/GNSS UART4 (U-blox UBX + NMEA-0183)
│       │   ├── buzzer.h/.c  # Driver còi Piezo PWM @ 1MHz trên PA15 + Luồng giai điệu UAV
│       │   ├── rgbled.h/.c  # Driver I2C2 điều khiển đèn LED RGB Toshiba TCA62724FMG
│       │   └── hrt.h/.c     # Đồng hồ định thời vi giây phần cứng 1us qua ARM DWT
│       ├── estimation/      # TẦNG 3: Thuật toán lọc số & Ước lượng tư thế bay (Đang phát triển)
│       └── control/         # TẦNG 4: Bộ điều khiển bay Cascaded PID & Mixer (Đang phát triển)
├── tools/                   # Bộ công cụ nạp, kiểm tra và giải mã dữ liệu bay
│   ├── make_px4.py          # Đóng gói binary .bin thành file chuẩn .px4 (Board ID: 9)
│   ├── px4_uploader.py      # Tiện ích giao tiếp với Bootloader Pixhawk để flash ROM
│   ├── download_log.py      # Tiện ích 1-click tải log MicroSD trực tiếp qua cáp USB
│   ├── parse_blackbox.py    # Giải mã file log nhị phân .BIN thành bảng dữ liệu .CSV
│   ├── test_serial_bidirectional.py # Script kiểm tra đọc/ghi cổng COM ảo
│   ├── test_safety_buzzer_adversarial.py # Script kiểm tra chéo (Adversarial Test) an toàn
│   └── test_concurrency_simulation.py # Mô phỏng kiểm định đa luồng, tranh chấp bus & DMA
├── docs/                    # Tài liệu lý thuyết điều khiển, toán học Quaternion & báo cáo
├── scripts/                 # Script mô phỏng Python (Quaternion, Mahony AHRS, PID)
├── build.bat                # Script 1-click: Tự động biên dịch và đóng gói .px4
├── upload.bat               # Script 1-click: Tự động tìm cổng COM và nạp firmware
├── AGENTS.md                # Bộ nhớ bối cảnh dự án (Codebase Memory cho AI & Kỹ sư)
├── HARDWARE.md              # Đặc tả phần cứng chi tiết Pixhawk 2.4.8 & BOM linh kiện
└── README.md                # Tài liệu tổng quan dự án & Hướng dẫn cộng tác
```

---

## 🚀 Hướng Dẫn Cài Đặt & Bắt Đầu Cho Cộng Tác Viên (Quick Start)

### 1. Chuẩn Bị Phần Cứng
- **Bắt buộc:** 01 Bo mạch **Pixhawk 2.4.8** (kèm cáp Micro-USB kết nối máy tính).
- **Khuyến nghị để kiểm tra đầy đủ tính năng:**
  - 01 Thẻ nhớ **MicroSD** (dung lượng 2GB - 32GB, định dạng FAT32).
  - 01 Module **GPS U-blox Neo-M8N** (cắm cổng GPS 5-pin).
  - 01 Tay điều khiển & bộ thu sóng **RC Receiver** hỗ trợ SBUS/PPM/DSM (cắm cổng RC IN).
  - 01 Module cảm biến nguồn **Power Module 3DR** + Pin LiPo 2S-6S (cắm cổng POWER 6-pin).
  - 01 Còi báo **Piezo Buzzer** (cắm cổng BUZZER 2-pin).
  - 01 Công tắc **Safety Switch** có đèn LED tích hợp (cắm cổng SWITCH 3-pin).

---

### 2. Thiết Lập Môi Trường Biên Dịch (Toolchain Setup)

Hệ thống hỗ trợ biên dịch tốt nhất trên môi trường **Windows** (hoặc Linux Ubuntu qua `make` tiêu chuẩn):

1. **Cài đặt GNU Arm Embedded Toolchain:**
   - Phiên bản khuyến nghị: **GCC 9-2020-q2-update (GCC 9.3.1)** hoặc mới hơn.
   - Tải về từ [Arm Developer](https://developer.arm.com/downloads/-/gnu-rm) và giải nén (ví dụ tại `C:\Users\<User>\px4-toolchain\bin` hoặc thêm vào biến môi trường `PATH`).
2. **Cài đặt tiện ích Build (Make):**
   - Đã tích hợp sẵn nếu bạn cài **Git for Windows** (nằm tại `C:\Program Files\Git\usr\bin\make.exe`).
3. **Cài đặt Python 3.8+ và thư viện giao tiếp nối tiếp:**
   ```bash
   pip install pyserial
   ```

---

### 3. Quy Trình 1-Click Biên Dịch & Nạp Firmware

#### Bước 1: Biên dịch Firmware (1-Click Build)
Chạy lệnh trực tiếp tại thư mục gốc của dự án:
```cmd
build.bat
```
*Hệ thống sẽ thực hiện 2 công đoạn tự động:*
1. Biên dịch toàn bộ nhân ChibiOS và mã nguồn firmware qua `make -j4` với cờ tối ưu hóa `USE_LTO = yes`.
2. Tự động đóng gói file nhị phân `build/Pixhawk_ChibiOS.bin` thành file nạp nén chuẩn **`firmware/build/Pixhawk_ChibiOS.px4`** (JSON metadata + zlib compression, `Board ID: 9`).

#### Bước 2: Nạp Firmware lên Bo Mạch Pixhawk (1-Click Upload)
Cắm cáp Micro-USB kết nối Pixhawk với máy tính, sau đó chạy:
```cmd
upload.bat
```
*Script sẽ tự động quét toàn bộ cổng COM, phát hiện PX4 Bootloader v5 và nạp firmware vào đúng địa chỉ Flash **`0x08004000`** (bảo vệ tuyệt đối 16KB bootloader đầu).*

---

### 4. Kiểm Tra Sau Khi Nạp Firmware Thành Công

1. **Quan sát đèn báo phần cứng:**
   - **Đèn đỏ FMU B/E** (chân `PE12`): Nhấp nháy đều đặn nhịp tim 1Hz (500ms sáng / 500ms tắt).
   - **Đèn LED RGB lớn**: Chạy chu trình kiểm tra POST (Đỏ $\rightarrow$ Xanh lá $\rightarrow$ Xanh dương), sau đó chuyển sang hiệu ứng thở **Cyan Breathing** (báo hiệu trạng thái Disarmed sẵn sàng).
   - **Còi Piezo Buzzer**: Phát giai điệu khởi động (`TUNE_STARTUP`).
2. **Kết nối Serial Terminal:**
   - Mở phần mềm Terminal (PuTTY, TeraTerm, VSCode Serial Monitor, hoặc chạy script `python tools/test_serial_bidirectional.py`) tại cổng COM ảo vừa xuất hiện, baud rate **`115200`**.
   - Bo mạch sẽ định kỳ truyền dữ liệu Telemetry ASCII và sẵn sàng nhận lệnh tương tác qua CLI.

---

## 💻 Hệ Thống Lệnh Mini-CLI Qua Cổng USB CDC

Hệ thống tích hợp một trình điều khiển dòng lệnh thời gian thực (**Mini-CLI**) độc lập qua cổng ảo USB CDC. Bạn có thể gõ trực tiếp các lệnh sau vào Serial Terminal để kiểm tra và cấu hình toàn bộ phần cứng:

### 1. Nhóm Lệnh Giám Sát An Toàn & Arming (Safety Supervisor)

| Lệnh CLI | Cú pháp | Chức năng chi tiết |
| :--- | :--- | :--- |
| **`safety`** | `safety` | Hiển thị chi tiết trạng thái **5 chốt chặn Pre-Arm checks** (Công tắc an toàn, tình trạng IMU, tín hiệu RC, vị trí cần ga, điện áp pin) và cờ ARM/DISARM hiện tại. |
| **`arm`** | `arm [force]` | Kích hoạt hệ thống (Arming). Nếu vi phạm Pre-Arm check, hệ thống sẽ từ chối và báo rõ nguyên nhân. Tùy chọn `force` cho phép kỹ sư bỏ qua Pre-Arm check trong môi trường thử nghiệm bàn thí nghiệm (Bench Test). |
| **`disarm`** | `disarm` | Khóa hệ thống (Disarming). Ngay lập tức ghìm toàn bộ ngõ ra động cơ về mức an toàn tuyệt đối ($900\mu\text{s}$) và đổi trạng thái LED sang Disarmed. |

### 2. Nhóm Lệnh Chẩn Đoán Ngoại Vi & Cảm Biến

| Lệnh CLI | Cú pháp | Chức năng chi tiết |
| :--- | :--- | :--- |
| **`rc_info`** | `rc_info` | Hiển thị giá trị xung PWM 16 kênh RC, độ lệch stick chuẩn hóa `[-1.0, 1.0]`, vị trí công tắc 3 nấc và cảnh báo mất sóng (RC Loss Failsafe). |
| **`batt_info`** | `batt_info` | Hiển thị điện áp pin (V), dòng điện tiêu thụ (A), dung lượng tích lũy Coulomb (mAh), tỷ lệ phần trăm còn lại (SoC %), số cell LiPo tự nhận diện (2S-6S) và trạng thái nguồn cấp qua chân `PB5` LTC4417. |
| **`gps_info`** | `gps_info` | Hiển thị kiểu định vị (No Fix, 2D Fix, 3D Fix), số lượng vệ tinh kết nối, tọa độ địa lý (Vĩ độ, Kinh độ, Độ cao MSL), tốc độ mặt đất và chỉ số phẩm chất hình học HDOP/VDOP. |
| **`gps_baud`** | `gps_baud <spd>` | Cấu hình tốc độ baud cho cổng GPS UART4 (9600, 38400, 57600, 115200). |
| **`buzzer`** | `buzzer <freq> <dur>` | Phát âm thanh tần số tùy chọn trên còi Piezo (`freq`: Hz, `dur`: ms). Ví dụ: `buzzer 2000 500`. |
| **`tone`** | `tone <tune_name>` | Phát giai điệu âm thanh UAV được định nghĩa trước: `startup`, `armed`, `disarmed`, `ready`, `error`, `battery`, `beep`. |

### 3. Nhóm Lệnh Kiểm Tra Động Cơ & Chip Phụ PX4IO

| Lệnh CLI | Cú pháp | Chức năng chi tiết |
| :--- | :--- | :--- |
| **`aux_test`** | `aux_test <ch> <pwm>` | Phát xung PWM thử nghiệm trên các cổng động cơ **AUX OUT 1-6** (`ch`: 1-6, `pwm`: 0.0 - 1.0 tương ứng $1000\mu\text{s} - 2000\mu\text{s}$). Ví dụ: `aux_test 1 0.15` (15% ga). |
| **`main_test`** | `main_test <ch> <pwm>` | Phát xung PWM thử nghiệm trên các cổng **MAIN OUT 1-8** qua chip phụ PX4IO. |
| **`io_info`** | `io_info` | Hiển thị phiên bản phần mềm PX4IO, trạng thái nút an toàn phần cứng, điện áp ray Servo (`vservo_mv`) và thống kê gói tin USART6. |
| **`safety_on`** | `safety_on` | Cưỡng bức khóa công tắc an toàn phần cứng trên PX4IO. |
| **`safety_off`** | `safety_off` | Cưỡng bức mở khóa công tắc an toàn phần cứng trên PX4IO. |

### 4. Nhóm Lệnh Thẻ Nhớ, Bộ Nhớ FRAM & Hệ Thống

| Lệnh CLI | Cú pháp | Chức năng chi tiết |
| :--- | :--- | :--- |
| **`sd_info`** | `sd_info` | Hiển thị thông số thẻ nhớ MicroSD: Định dạng file system (FAT32), tổng dung lượng (MB/GB), dung lượng còn trống và kích thước sector. |
| **`log_list`** | `log_list` | Liệt kê toàn bộ các file log bay dạng nhị phân có trong thư mục `/LOGS/` trên thẻ nhớ kèm kích thước từng file. |
| **`log_dump`** | `log_dump <id/name>` | Truyền trực tiếp dữ liệu nhị phân của file log qua cổng USB với tốc độ cao. |
| **`log_delete`** | `log_delete <name>` | Xóa một file log chỉ định khỏi thẻ nhớ MicroSD. |
| **`boot_info`** | `boot_info` | Đọc số lần khởi động tích lũy (Boot Counter) được lưu vĩnh viễn trên chip FRAM FM25V02A. |
| **`param_list`** | `param_list` | Liệt kê toàn bộ các tham số cấu hình bay và hệ số Calib cảm biến đang được lưu trong FRAM bảo vệ bằng CRC32. |
| **`telem_info`** | `telem_info` | Hiển thị thống kê truyền nhận của hai cổng UART không dây TELEM1 (`USART2`) và TELEM2 (`USART3`). |
| **`telem_test`** | `telem_test <1\|2> <msg>`| Gửi chuỗi ký tự thử nghiệm ra cổng TELEM1 hoặc TELEM2. |
| **`reboot`** | `reboot` | Khởi động lại vi điều khiển STM32F427 và quay về chế độ Bootloader để sẵn sàng nạp firmware mới. |

---

## 📊 Ghi Hộp Đen Nhật Ký Bay & Phân Tích (Blackbox Logging)

Hệ thống được trang bị cơ chế ghi dữ liệu bay tốc độ cao (**Blackbox Flight Logger**) hoạt động hoàn toàn phi đồng bộ:
- **Tần số ghi dữ liệu:** $50\text{ Hz}$ (chu kỳ $20\text{ms}$/mẫu).
- **Kiến trúc bộ đệm:** Lock-free Ring Buffer FIFO $16\text{ KB}$ đặt trong RAM. Luồng `LoggerThread` sẽ gom dữ liệu thành từng cụm $512\text{ bytes}$ (1 sector) và ghi thẳng xuống thẻ nhớ qua **SDIO 4-bit DMA** mà không làm gián đoạn các luồng điều khiển bay tốc độ cao ($1000\text{ Hz}$).
- **Cấu trúc gói tin nhị phân (Binary Log Packet):** Chứa dấu vết thời gian $1\mu\text{s}$ (`hrt_micros`), dữ liệu thô IMU (Gyro X/Y/Z, Accel X/Y/Z), Áp suất/Độ cao Baro, Từ trường Mag X/Y/Z, Tọa độ GPS, Điện áp/Dòng pin, Kênh RC Input và Giá trị xuất xung PWM AUX 1-4.

### 1. Tải Log Trực Tiếp Qua Cáp USB (Không Cần Tháo Thẻ Nhớ)
Sử dụng công cụ viết sẵn trong thư mục `tools/`:
```bash
# Xem danh sách log trên thẻ nhớ
python tools/download_log.py COM38 --list

# Tải file log cụ thể về máy tính
python tools/download_log.py COM38 LOG0001.BIN -o flight_test_01.bin
```

### 2. Giải Mã Dữ Liệu Thành File CSV Để Vẽ Đồ Thị
Sau khi tải file nhị phân về, chạy script chuyển đổi:
```bash
python tools/parse_blackbox.py flight_test_01.bin -o flight_test_01.csv
```
*File CSV tạo ra có thể mở trực tiếp bằng Microsoft Excel, MATLAB hoặc Python Pandas để trực quan hóa dao động góc, đáp ứng bước của bộ điều khiển PID và phát hiện rung động cánh quạt.*

---

## 🌿 Quy Chuẩn Đóng Góp & Phát Triển (Collaboration & Git Workflow)

Để bảo đảm tính ổn định tuyệt đối của hệ thống bay, toàn bộ các thành viên tham gia phát triển dự án bắt buộc phải tuân thủ nghiêm ngặt quy trình làm việc sau:

### 1. Cấu Trúc Các Nhánh Git (Branching Strategy)
- **`main`**: Nhánh phát hành ổn định (Production Release). Chỉ merge từ `base_dev` khi toàn bộ hệ thống đã vượt qua các bài bay thực nghiệm.
- **`base_chibios`**: Nhánh móng chuẩn RTOS (Baseline ChibiOS 21.11.x). Đóng băng làm mốc tham chiếu ổn định tuyệt đối về Clock, Bootloader, USB CDC và Task Blinker.
- **`base_dev`** *(Nhánh làm việc chính)*: Nhánh tích hợp các tính năng cốt lõi đã được kiểm tra chéo thành công.
- **`feat/<tên-tính-năng>`**: Các nhánh phát triển tính năng riêng lẻ (ví dụ: `feat/mahony_ahrs`, `feat/cascaded_pid`). Luôn phân nhánh từ `base_dev` và tạo Pull Request gộp trở lại sau khi đã vượt qua các bài kiểm tra thực nghiệm.

### 2. Tiêu Chuẩn Viết Code (Coding Conventions)
- **Chuẩn ngôn ngữ:** C99 thuần túy. Sử dụng kiểu dữ liệu định kích thước rõ ràng của `<stdint.h>` (`uint32_t`, `int16_t`, `float`).
- **Đặt tên (Naming Convention):**
  - Mọi hàm và biến toàn cục của module phải có tiền tố định danh subsystem (ví dụ: `mpu6000_init()`, `battery_get_data()`, `safety_arm()`).
  - Tên hằng số và Macro phải viết hoa toàn bộ: `MPU6000_WHOAMI_VAL`, `SAFETY_FAILSAFE_TIMEOUT_US`.
- **An toàn số học & Giới hạn biên (Defensive Programming):**
  - Luôn kiểm tra chia cho 0 trước mọi phép chia (`if (fabsf(denom) < 1e-6f) return ...;`).
  - Ràng buộc giá trị mảng và chuỗi bằng `sizeof()` hoặc hằng số giới hạn; tuyệt đối không sử dụng `strcpy`/`sprintf` không an toàn (sử dụng `strncpy`, `chsnprintf`).
  - Kiểm tra ép biên góc và giá trị PWM bằng các hàm kẹp (`fminf`, `fmaxf`).
- **Quản lý tài nguyên đa luồng (Thread Concurrency):**
  - Mọi biến dữ liệu trạng thái được đọc/ghi giữa nhiều luồng phải được bảo vệ bằng `mutex_t` hoặc nguyên tử (atomic snapshot).
  - Không giữ Mutex trong các đoạn code thực hiện giao tiếp ngoại vi chậm hoặc có độ trễ lớn (I2C, SPI block, SDIO write).

---

## 🗺️ Lộ Trình Phát Triển Dự Án (Roadmap)

### Đã Hoàn Thành (Milestones Achieved)
- [x] **Giai đoạn 0: Nền tảng RTOS & BSP (Tầng 1):** Thiết lập ChibiOS 21.11.x, HSE 24MHz, bảo vệ Silicon Errata ES0206, PX4 Bootloader v5, USB CDC-ACM Virtual COM.
- [x] **Giai đoạn 1: Subsystem Thông Báo & Còi Báo (Tầng 2):** Driver LED RGB Toshiba TCA62724FMG (I2C2 DMA @ 50Hz) và Driver còi Piezo Buzzer (TIM2_CH1 PWM @ 1MHz, PA15) tích hợp luồng giai điệu UAV.
- [x] **Giai đoạn 2: Cảm Biến Bay Cốt Lõi (Tầng 2):**
  - Driver IMU MPU-6000 @ 1000Hz (SPI1 DMA 10.5MHz, ngắt EXTI15 DRDY `PD15`, đồng hồ ARM DWT 1µs, bù bias tĩnh).
  - Driver Khí áp kế MS5607 / MS5611 @ 50Hz (SPI1, bù nhiệt bậc 2 64-bit, tự nhận diện die).
  - Driver La bàn số IST8310 @ 10Hz (I2C2, bù xoay `ROTATION_YAW_180`).
  - Xác thực thực nghiệm các chip không hàn (DNP) trên bo clone: ST L3GD20H & LSM303D $\rightarrow$ Chuẩn hóa kiến trúc Single-IMU.
- [x] **Giai đoạn 3: Bộ Nhớ, Logging & Điều Khiển Động Cơ (Tầng 2):**
  - Ghi hộp đen nhật ký bay MicroSD Card (SDIO 4-bit DMA @ 24MHz + FatFS + Ring Buffer FIFO 16KB).
  - Quản lý tham số vĩnh cửu FRAM FM25V02A 32KB (SPI2 DMA + mã hóa CRC32).
  - Driver động cơ trực tiếp PWM AUX OUT 1-6 (TIM1 & TIM4 @ 400Hz, độ trễ 0ns).
  - Driver giao tiếp chip phụ an toàn PX4IO & MAIN OUT 1-8 (USART6 @ 1.5 Mbps).
- [x] **Giai đoạn 4: Thu Sóng RC, Đo Pin & Định Vị GPS (Tầng 2):**
  - Bộ giải mã 16 kênh tay điều khiển RC IN (SBUS/PPM/DSM) qua chip phụ PX4IO.
  - Driver giám sát pin LiPo & nguồn điện (ADC1 DMA2, bảo vệ LTC4417 PB5).
  - Driver định vị vệ tinh GPS/GNSS trên UART4 (U-blox UBX + NMEA-0183 @ 5Hz, tự dò baud rate).
  - Driver truyền thông kép TELEM1 (USART2) & TELEM2 (USART3) kết nối Modem không dây.
- [x] **Giai đoạn 5: Giám Sát An Toàn & Arming Supervisor (Tầng 5):**
  - Module `src/safety/safety.h/.c` quản lý 5 chốt chặn Pre-Arm checks, cơ chế Failsafe khi mất sóng RC, bảo vệ Mutex phi đệ quy và đồng bộ trạng thái trực quan với RGB LED & Còi Buzzer.
- [x] **Kiểm Toán An Toàn Bộ Nhớ & Xác Thực Đa Luồng Toàn Diện:**
  - Hoàn tất rà soát tĩnh 21 file mã nguồn (`firmware_safety_audit.md`): Khắc phục 7 lỗi rủi ro (giải phóng mutex phục hồi SPI1 MPU6000, kiểm tra reply code PX4IO, tách luồng Telemetry độc lập với USB, hỗ trợ ngưỡng pin 2S LiPo, bảo vệ UBX unpack tránh UB, xử lý timeout chống nghẽn ghi Blackbox).
  - Vượt qua 100% (5/5) bài kiểm tra mô phỏng đa luồng tải cao (`test_concurrency_simulation.py`): Chứng minh không có xung đột bus SPI1/I2C2, không xung đột kênh DMA, không deadlock và kiểm chứng tính toàn vẹn Blackbox Ring Buffer.

---

- [x] **Giai đoạn 6: Tầng Lọc Số & Ước Lượng Trạng Thái (Tầng 3):**
  - [x] Thư viện Toán học Quaternion NED/FRD, Bộ lọc số (PT1, Biquad 30Hz, Notch, Median 5 mẫu).
  - [x] Thuật toán ước lượng góc nghiêng **Mahony AHRS Quaternion 4D** (@ 1000Hz) + La bàn IST8310/HMC5883L bù nghiêng 3D.
  - [x] Bộ lọc hợp nhất độ cao **Inertial Altitude Estimator** (@ 1000Hz IMU + 50Hz Baro MS5607/MS5611 kèm Median 5 + PT1 3Hz & Auto-Zero mặt đất) và **Position KF** (WGS84 NED + GPS).
- [x] **Giai đoạn 7: Bộ Điều Khiển Phân Tầng, Mixer & Trạm Mặt Đất (Tầng 4 & GCS):**
  - [x] Bộ điều khiển góc nghiêng (Angle Square-Root P @ 50Hz), Tốc độ góc (Rate Cascaded PID @ 1000Hz + Gyro PT1 80Hz) & Alt-Hold PID.
  - [x] Ma trận trộn ga **Quad-X Motor Mixer** xuất PWM Timer AUX 1-4 (`M1/M2 CW, M3/M4 CCW`, `1080 µs` Armed Idle).
  - [x] Trạm mặt đất **Aero-Rust GCS** (PFD/3D HUD, Tab `MOT`, `CLI`, `PRM` đồng bộ FRAM, `RC`, `CAL` 6-Side/6-Point/Gyro Stillness, nút `📋 LOG`).
  - [x] Bộ kiểm thử **Host-SIL C (`8/8 PASS`)** và kiểm định đa luồng/đối kháng.

### Kế Hoạch Tiếp Theo (Upcoming Milestones)
- [ ] **Giai đoạn 8: Tự Hành Tầng 5 & Truyền Thông Nâng Cao:**
  - [ ] Bộ điều khiển vị trí **Position Hold (Loiter)**, **Waypoint Navigation** & **RTL 5 bước**.
  - [ ] Giao thức **MAVLink 2.0** không dây qua TELEM1 / TELEM2 & Companion Computer **ROS 2 Offboard**.
  - [ ] Hiệu chuẩn **Level Horizon (`SENS_BOARD_*_OFF`)**, **RC Min/Trim/Max** và bay thử nghiệm hoàn chỉnh (Maiden Flight).

---

## 📄 Bản Quyền & Giấy Phép (License)

Dự án được phát hành dưới giấy phép **GPLv3 / Apache 2.0** tương thích với các thành phần của ChibiOS/RT và PX4 Bootloader. Mọi đóng góp từ cộng đồng đều được hoan nghênh và ghi nhận trên tinh thần chia sẻ mã nguồn mở.
