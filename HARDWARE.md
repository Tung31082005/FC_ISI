# PIXHAWK 2.4.8 (FMUv3) & UAV SYSTEM - HARDWARE MASTER SPECIFICATION

Tài liệu đặc tả toàn diện phần cứng của hệ thống điều khiển bay: bao gồm chi tiết toàn bộ linh kiện trên bo mạch Pixhawk 2.4.8 (FMUv3) và danh mục vật tư phần cứng đầy đủ của máy bay không người lái (UAV Multi-rotor).

---

## PHẦN 1: ĐẶC TẢ TOÀN BỘ PHẦN CỨNG BO MẠCH PIXHAWK 2.4.8 (FMUv3)

Bo mạch Pixhawk 2.4.8 là hệ thống điều khiển bay kiến trúc kép (Dual-MCU): vi điều khiển chính **FMU (Flight Management Unit)** xử lý thuật toán thời gian thực và vi điều khiển phụ **PX4IO (Input/Output Co-processor)** quản lý an toàn và điều khiển động cơ.

```text
┌────────────────────────────────────────────────────────────────────────────────────────┐
│                               PIXHAWK 2.4.8 (FMUv3)                                    │
│                                                                                        │
│  ┌──────────────────────────────────────────────────────────────────────────────────┐  │
│  │                    FMU CHÍNH: STM32F427VIT6 (168MHz, 2MB Flash)                  │  │
│  │  - IMU 1: MPU-6000 (SPI1 @ 1000Hz)          - Barometer: MS5607/MS5611 (SPI1)   │  │
│  │  - Mag 1: IST8310 (I2C2 @ 10Hz)             - LED RGB: TCA62724 (I2C2)          │  │
│  │  - Gyro 2: L3GD20H (SPI1)                   - Mag/Acc 2: LSM303D (SPI1)         │  │
│  │  - FRAM: FM25V02A 256Kb (SPI2)              - MicroSD: SDIO 4-bit DMA           │  │
│  │  - Cổng AUX 1-6 (TIM1/TIM4 PWM/DShot)       - Power Switch: PE3 (Sensor 3.3V)   │  │
│  └──────────────────────────────────────────────────────────────────────────────────┘  │
│                                           │  UART8 (Bus nội bộ FMU <-> IO)             │
│                                           v                                            │
│  ┌──────────────────────────────────────────────────────────────────────────────────┐  │
│  │                  PX4IO CO-PROCESSOR: STM32F100C8T6 (24MHz, 64KB Flash)           │  │
│  │  - Quản lý 8 cổng MAIN OUT 1-8 (PWM 50-400Hz)                                    │  │
│  │  - Mạch ngắt khẩn cấp Fail-safe cơ học (Manual Override)                         │  │
│  │  - Giải mã tín hiệu RC IN (PPM / SBUS / DSM) & Nút Safety Switch                 │  │
│  └──────────────────────────────────────────────────────────────────────────────────┘  │
│                                                                                        │
│  ┌──────────────────────────────────────────────────────────────────────────────────┐  │
│  │                         HỆ THỐNG NGUỒN ĐIỆN ĐA TẦNG                              │  │
│  │  - LTC4417: Tự động chuyển nguồn 3 cổng (USB, Power 1, Power 2)                  │  │
│  │  - TPS79633: LDO 3.3V cấp nguồn cho toàn bộ cảm biến analog                      │  │
│  │  - TPS79628: LDO 2.8V                                                            │  │
│  │  - LM2731: Mạch Boost 5V cho cổng USB                                            │  │
│  └──────────────────────────────────────────────────────────────────────────────────┘  │
└────────────────────────────────────────────────────────────────────────────────────────┘
```

### 1.1. Bảng phân bổ toàn bộ 24 thành phần phần cứng bo mạch Pixhawk 2.4.8:

| STT | Tên thành phần | Mã linh kiện (Part Number) | Chân vi điều khiển (MCU Pinout) | Bus giao tiếp | Trạng thái | Chức năng trong hệ thống |
| :---: | :--- | :--- | :--- | :--- | :---: | :--- |
| **1** | **Vi điều khiển chính (FMU)** | **STM32F427VIT6** | LQFP100 (168MHz, 2MB Flash, 256KB RAM) | Bus nội bộ | ✅ **HOÀN THÀNH** | Trái tim xử lý ChibiOS RTOS, ước lượng tư thế AHRS và bộ điều khiển PID. |
| **2** | **Bộ dao động thạch anh** | Crystal HSE | `PH0` (OSC_IN), `PH1` (OSC_OUT) | Thạch anh 24.000 MHz | ✅ **HOÀN THÀNH** | Tạo xung nhịp 168MHz CPU và 48MHz chuẩn tuyệt đối cho USB OTG FS. |
| **3** | **Đèn nhịp tim FMU B/E** | LED Đỏ (FMU Boot/Error) | `PE12` (Active-LOW, Open-Drain) | GPIO Output | ✅ **HOÀN THÀNH** | Luồng `BlinkerThread` 1Hz giám sát scheduler RTOS không bị treo. |
| **4** | **Cổng ảo USB Telemetry** | Micro-USB Type-B | `PA11` (OTG_FS_DM), `PA12` (OTG_FS_DP), `PA9` (VBUS) | USB OTG FS (Full-Speed) | ✅ **HOÀN THÀNH** | Cổng giao tiếp nạp code, truyền telemetry và debug Serial Monitor. |
| **5** | **Đèn thông báo trạng thái** | Toshiba **TCA62724FMG** | `PB10` (SCL), `PB11` (SDA) | **I2C2** (Địa chỉ `0x55`) | ✅ **HOÀN THÀNH** | Hiển thị trạng thái bay: Khởi động, Hiệu chuẩn, Khóa, Mở khóa, Lỗi. |
| **6** | **Cảm biến IMU chính** | InvenSense **MPU-6000** | `PC2` (CS), `PD15` (EXTI15 DRDY), `PA5-7` (SPI1) | **SPI1** (10.5 MHz Mode 3) | ✅ **HOÀN THÀNH** | Đọc Accel + Gyro 1000Hz đồng bộ ngắt phần cứng, bù bias tĩnh. |
| **7** | **Cảm biến khí áp kế** | MEAS **MS5607 / MS5611** | `PD7` (CS), `PA5-7` (SPI1) | **SPI1** (10.5 MHz Mode 3) | ✅ **HOÀN THÀNH** | Luồng 50Hz, tự động nhận diện die, bù nhiệt bậc 2, xuất độ cao thô. |
| **8** | **La bàn số chính (Mag)** | iSentek **IST8310** | `PB10` (SCL), `PB11` (SDA) | **I2C2** (Địa chỉ `0x0E`) | ✅ **HOÀN THÀNH** | Đo từ trường 3 trục, lọc 16x AVGCNTL, bù góc xoay `ROTATION_YAW_180`. |
| **9** | **Nguồn cấp cảm biến 3.3V** | MOSFET Power Switch | `PE3` (`LINE_VDD_3V3_SENSORS_EN`) | GPIO Output | ✅ **HOÀN THÀNH** | Đóng/ngắt nguồn 3.3V cảm biến, tự động Power-cycle reset chống treo bus. |
| **10** | **Cảm biến Accel/Mag phụ** | STMicroelectronics **LSM303D** | `PC15` (CS), `PE5` (Mag DRDY), `PE4` (Acc DRDY) | **SPI1** (10.5 MHz) | ⚠️ **DNP (Không hàn)** | Đã xác thực thực nghiệm: Bo mạch clone không hàn linh kiện (C15 trả về 0xFF). Chức năng Mag đã có IST8310 đảm nhiệm. |
| **11** | **Con quay hồi chuyển phụ** | STMicroelectronics **L3GD20H** | `PC13` (CS), `PD14` (DRDY), `PA5-7` (SPI1) | **SPI1** (10.5 MHz Mode 3) | ⚠️ **DNP (Không hàn)** | Đã hoàn thành driver chuẩn PX4/ST (hỗ trợ Plug & Play). Thực nghiệm xác nhận clone không hàn chip (C13 trả về 0xFF, pin toggle OK). Hệ thống chuẩn hóa Single-IMU (MPU-6000 @ 1000Hz). |
| **12** | **Bộ nhớ tham số FRAM** | Ramtron **FM25V02A** | `PD10` (CS), `PB13` (SCK), `PB14` (MISO), `PB15` (MOSI) | **SPI2** (10.5 MHz Mode 3) | ✅ **HOÀN THÀNH** | Đã xác thực thực nghiệm: Nhận diện thành công chip Cypress FM25V02A (32KB), tích hợp phân tầng quản lý tham số `param_mgr` bảo vệ CRC32, tự động ghi nhận boot counter và lưu trữ bảng PID/Calib. |
| **13** | **Khe cắm thẻ nhớ** | MicroSD Card Slot | `PC8` (D0), `PC9` (D1), `PC10` (D2), `PC11` (D3), `PC12` (CLK), `PD2` (CMD) | **SDIO** (4-bit DMA @ 24MHz) | ✅ **HOÀN THÀNH** | Đã xác thực thực nghiệm: SDIO DMA2 Stream 6, mount FatFS FAT32 thành công (nhận diện thẻ 4GB/32GB), tự động ghi nhật ký boot /LOGS/BOOT.TXT. |
| **14** | **Cổng động cơ AUX OUT 1-4** | Chân cắm Servo (Header 3x6) | `PE14` (CH1), `PE13` (CH2), `PE11` (CH3), `PE9` (CH4) | **TIM1** (PWM 400Hz / DShot) | ✅ **HOÀN THÀNH** | Lái trực tiếp bởi FMU qua bộ định thời phần cứng TIM1 tần số 400Hz, độ trễ bằng 0, lệnh CLI `aux_test`. |
| **15** | **Cổng động cơ AUX OUT 5-6** | Chân cắm Servo | `PD13` (CH5), `PD14` (CH6) | **TIM4** (PWM 400Hz) | ✅ **HOÀN THÀNH** | Kênh mở rộng cho Gimbal camera, Servo cánh tà hoặc Motor 5-6 tần số 400Hz. |
| **16** | **Cổng động cơ MAIN OUT 1-8** | Chân cắm Servo (Header 3x8) | Điều khiển bởi **STM32F100C8T6** qua bus nội bộ USART6 @ 1.5 Mbps | **PX4IO PWM** (50Hz) | ✅ **HOÀN THÀNH** | 8 cổng xuất xung qua chip IO phụ có mạch an toàn cơ học Fail-safe, luồng độc lập `PX4IO_Thread` @ 50Hz. |
| **17** | **Cổng truyền thông TELEM1** | JST-GH 6-pin | `PD5` (TX), `PD6` (RX), `PD3` (CTS), `PD4` (RTS) | **USART2** (Baud 57600) | ✅ **HOÀN THÀNH** | Cổng UART thuần ChibiOS SD2 truyền nhận dữ liệu với module Radio 3DR/SiK hoặc thiết bị ngoài. |
| **18** | **Cổng truyền thông TELEM2** | JST-GH 6-pin | `PD8` (TX), `PD9` (RX), `PD11` (CTS), `PD12` (RTS) | **USART3** (Baud 57600 / 921600) | ✅ **HOÀN THÀNH** | Cổng UART thuần ChibiOS SD3 kết nối máy tính nhúng đồng hành hoặc màn hình OSD. |
| **19** | **Cổng định vị vệ tinh GPS** | JST-GH 6-pin (UART4 + I2C1) | `PA0` (TX), `PA1` (RX) + `PB8` (SCL), `PB9` (SDA) | **UART4** (SD4 @ 38400) | ✅ **HOÀN THÀNH** | Đọc dữ liệu tọa độ vệ tinh GPS/GNSS hỗ trợ đồng thời nhị phân UBX (NAV-PVT, POSLLH, STATUS) & NMEA (GGA, RMC), tự động dò baud rate, lệnh CLI `gps_info`. |
| **20** | **Cổng thu sóng tay cầm RC IN** | Header 3-pin | Kết nối chip phụ STM32F100 (PX4IO) qua bus USART6 @ 1.5 Mbps | **PX4IO RCIN** | ✅ **HOÀN THÀNH** | Giải mã tín hiệu SBUS, PPM, DSM từ tay cầm qua chip IO, chuẩn hóa stick [-1.0, 1.0], deadband +/-20us, failsafe timeout 500ms, lệnh CLI `rc_info`. |
| **21** | **Cảm biến nguồn pin POWER** | Molex / JST-GH 6-pin | `PA2` (ADC1_IN2 - Áp), `PA3` (ADC1_IN3 - Dòng), `PA4` (5V Sens), `PB5` (Brick Valid) | **ADC1** (DMA2 Stream 4 @ 20Hz) | ✅ **HOÀN THÀNH** | Giám sát điện áp/dòng điện pin LiPo (2S-6S), tự động nhận diện cell count, đếm mAh, chống đọc ảo qua chân LTC4417 PB5, lệnh CLI `batt_info`. |
| **22** | **Còi báo hiệu (Buzzer)** | Header 2-pin | `PA15` (TIM2_CH1) | **TIM2** (PWM Tone Alarm) | ⏳ *Sắp triển khai* | Phát âm thanh bíp cảnh báo cất cánh, pin yếu, mất tín hiệu sóng. |
| **23** | **Nút an toàn (Safety Switch)** | Header 2-pin (kèm đèn LED) | `PE10` (Nút bấm Input Pull-up), `PE12` (Đèn LED) | GPIO Input / Output | ⏳ *Sắp triển khai* | Nút bấm an toàn cơ học bắt buộc phải giữ 1 giây trước khi Arm động cơ. |
| **24** | **Cổng Bus CAN** | JST-GH 4-pin | `PB8` (CAN1_RX), `PB9` (CAN1_TX) qua chip TCAN334 | **CAN1** (1 Mbps DroneCAN) | ⏳ *Chưa kích hoạt* | Kết nối cảm biến chuẩn hàng không DroneCAN / UAVCAN (ESC, GPS, Lidar). |

---

## PHẦN 2: ĐẶC TẢ TOÀN BỘ PHẦN CỨNG HỆ THỐNG MÁY BAY UAV (QUAD-X)

Dưới đây là danh mục toàn bộ vật tư phần cứng cấu thành nên một chiếc máy bay không người lái Quadcopter tự hành hoàn chỉnh xoay quanh mạch Pixhawk 2.4.8:

```text
┌────────────────────────────────────────────────────────────────────────────────────────┐
│                        HỆ THỐNG MÁY BAY KHÔNG NGƯỜI LÁI (UAV QUAD-X)                   │
├────────────────────────────────────────────────────────────────────────────────────────┤
│ 1. KHUNG THÂN & ĐỘNG LỰC HỌC:                                                          │
│    - Khung sườn: F450 / S500 Quadcopter (Sải cánh chéo 450mm - 500mm, trọng lượng nhẹ) │
│    - Động cơ: 4x Động cơ không chổi than Brushless 2212 / 2216 920KV (Lực nâng ~900g) │
│    - Điều tốc: 4x ESC 30A - 40A (Hỗ trợ PWM 400Hz / BLHeli DShot300)                  │
│    - Cánh quạt: 2 cặp cánh 9450 hoặc 1045 (2 cánh thuận CW, 2 cánh nghịch CCW)         │
├────────────────────────────────────────────────────────────────────────────────────────┤
│ 2. HỆ THỐNG NGUỒN ĐIỆN & PHÂN PHỐI:                                                    │
│    - Pin nguồn: LiPo 3S (11.1V) hoặc 4S (14.8V) dung lượng 3300mAh - 5200mAh 30C-50C  │
│    - Mạch cảm biến nguồn (Power Module): 3DR / PM02 (Hạ áp 5.3V 3A cấp nguồn sạch +     │
│      chia áp đo Volt chân PA2 và đo Dòng điện Shunt chân PA3)                          │
│    - Mạch phân phối điện (PDB - Power Distribution Board) tích hợp trên bản mạch F450   │
├────────────────────────────────────────────────────────────────────────────────────────┤
│ 3. TRUYỀN THÔNG & ĐIỀU KHIỂN:                                                          │
│    - Tay cầm điều khiển (TX): RadioMaster TX16S / Boxer / Pocket                       │
│    - Bộ thu sóng (RX): ExpressLRS (ELRS 2.4GHz) hoặc FrSky R-XSR (Giao tiếp SBUS/CRSF) │
│    - Bộ truyền dữ liệu mặt đất (Telemetry Radio): 3DR Telemetry 433MHz/915MHz 500mW    │
│    - Trạm mặt đất (GCS): Máy tính hoặc Tablet chạy phần mềm QGroundControl             │
├────────────────────────────────────────────────────────────────────────────────────────┤
│ 4. HỆ THỐNG ĐỊNH VỊ & CẢM BIẾN MỞ RỘNG:                                                │
│    - Module GPS/GNSS: U-blox NEO-M8N / M9N có anten gốm định vị vệ tinh GPS/GLONASS     │
│    - La bàn ngoài (External Compass): QMC5883L / IST8310 tích hợp trên cột GPS        │
│      (đặt cách xa 15cm khỏi dây nguồn để không bị nhiễu từ trường động cơ)             │
│    - Cảm biến đo độ cao khoảng cách (Lidar Rangefinder): Benewake TFmini Plus (UART)   │
│    - Cảm biến dòng quang (Optical Flow): MTF-01 / PMW3901 bay trong nhà không có GPS   │
├────────────────────────────────────────────────────────────────────────────────────────┤
│ 5. MÁY TÍNH ĐỒNG HÀNH TỰ HÀNH CAO CẤP (Tùy chọn - Companion Computer):                 │
│    - Bo mạch: Raspberry Pi 4/5 (4GB/8GB) hoặc NVIDIA Jetson Orin Nano                  │
│    - Hệ điều hành: Ubuntu 22.04 LTS Server + ROS 2 Humble                              │
│    - Cầu nối truyền tin: Micro-XRCE-DDS Agent hoặc MAVROS giao tiếp qua cổng TELEM2    │
│    - Camera thị giác máy tính: Intel RealSense D435i / Camera CSI Stereo               │
└────────────────────────────────────────────────────────────────────────────────────────┘
```

---

## PHẦN 3: ĐỐI CHIẾU TIẾN ĐỘ THI CÔNG NGĂN XẾP PHẦN MỀM (FIRMWARE PROGRESS)

```text
TẦNG 1: NỀN TẢNG RTOS & PHẦN CỨNG (Base RTOS)           ── [100% HOÀN THÀNH]
  ├── ChibiOS 21.11.x Preemptive Scheduler (< 1us)     ── [OK]
  ├── Clock Tree 168MHz STM32F427 & 48MHz USB FS       ── [OK]
  ├── Silicon Errata ES0206 Protection                 ── [OK]
  ├── USB CDC-ACM Virtual COM Port                     ── [OK]
  ├── Power Rail Switch PE3 (Sensor 3.3V Reset)        ── [OK]
  └── Heartbeat Blinker PE12 1Hz                       ── [OK]

TẦNG 2: DRIVER NGOẠI VI & CẢM BIẾN (Hardware Drivers)    ── [100% HOÀN THÀNH CỐT LÕI]
  ├── MPU-6000 IMU (SPI1 DMA 10.5MHz @ 1000Hz EXTI15)  ── [OK]
  ├── MS5607 / MS5611 Baro (SPI1 52Hz Bất đồng bộ)     ── [OK]
  ├── IST8310 Mag (I2C2 10Hz, Bù ROTATION_YAW_180)     ── [OK]
  ├── TCA62724FMG RGB LED (I2C2 50Hz Thông báo bay)    ── [OK]
  ├── FM25V02A FRAM & MicroSD FatFS Logger (SPI2/SDIO) ── [OK]
  ├── PX4IO STM32F100 8CH MAIN & 16CH RC IN (USART6)   ── [OK]
  ├── Dual Telemetry Ports TELEM1 & TELEM2 (UART2/3)   ── [OK]
  ├── Battery & Power Module Monitor (ADC1 DMA PA2-4)  ── [OK]
  ├── GPS / GNSS Receiver Decoder (UART4 UBX/NMEA 5Hz) ── [OK]
  └── Dual I2C Bus & Auto-Scanner (I2C1 Ext & I2C2 Int)── [OK]

TẦNG 3: LỌC SỐ & ƯỚC LƯỢNG TRẠNG THÁI (AHRS & Fusion)   ── [ĐANG BẮT ĐẦU]
  ├── Mahony AHRS Quaternion 4D (@ 400Hz)              ── [⏳ BƯỚC TIẾP THEO]
  └── Inertial Altitude Estimator (EKF Acc Z + Baro)   ── [⏳ BƯỚC TIẾP THEO]

TẦNG 4: BỘ ĐIỀU KHIỂN & ĐỘNG LỰC HỌC (Flight Control)    ── [CHƯA BẮT ĐẦU]
  ├── Angle P Loop -> Rate Cascaded PID Loop (@ 400Hz) ── [CHƯA BẮT ĐẦU]
  └── Quad-X Motor Mixer & Timer PWM AUX 1-4           ── [CHƯA BẮT ĐẦU]

TẦNG 5: TRUYỀN THÔNG & TỰ HÀNH (Telemetry & ROS 2)       ── [CHƯA BẮT ĐẦU]
  ├── Giao thức MAVLink 2.0 (TELEM1 / USB)             ── [CHƯA BẮT ĐẦU]
  └── uXRCE-DDS Client kết nối ROS 2 (TELEM2)          ── [CHƯA BẮT ĐẦU]
```
