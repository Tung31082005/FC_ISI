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

## ⚙️ Phần Cứng Mục Tiêu: Pixhawk 2.4.8 (FMUv3)

| Thành phần | Thông số kỹ thuật | Ghi chú cấu hình phần mềm |
| :--- | :--- | :--- |
| **MCU Chính** | **STM32F427VIT6** (ARM Cortex-M4F) | 168 MHz, 2MB Flash, 256KB RAM, Hardware FPU |
| **Xung nhịp ngoài** | Crystal HSE **24.000 MHz** | $M=24, N=336, P=2, Q=7 \implies 168\text{MHz}$ SYSCLK, $48\text{MHz}$ USB |
| **Bootloader** | PX4 Bootloader v5 (`Board ID: 9`) | Nạp tại offset Flash `0x08004000` (giữ nguyên Bootloader) |
| **Cảm biến IMU 1** | **InvenSense MPU-6000** | Giao tiếp SPI1 (CS: `PC2`), hỗ trợ đọc ngắt / DMA |
| **Khí áp kế** | **MEAS MS5611-01BA03** | Giao tiếp SPI1 (CS: `PD7`), đo độ cao khí quyển |
| **Cảm biến phụ** | LSM303D (Accel/Mag) + L3GD20H (Gyro) | Giao tiếp SPI1 (CS: `PC15` / `PC1`) |
| **Cổng USB** | STM32 OTG_FS (Full-Speed) | `PA11` (DM), `PA12` (DP), `PA9` (VBUS) |
| **Đèn LED B/E** | FMU Boot/Error LED trên chân **PE12** | Cấu hình Open-Drain, Active-LOW |
| **Cổng động cơ** | Cổng AUX OUT 1-6 | Chân điều khiển trực tiếp từ TIM1/TIM4 của STM32F427 |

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

- [x] **Giai đoạn 0:** Thiết lập RTOS ChibiOS 21.11.x, bảo vệ Silicon Errata, nạp qua Bootloader v5, USB CDC-ACM.
- [ ] **Giai đoạn 1:** Xây dựng driver SPI1 DMA đọc cảm biến IMU **MPU-6000** (Gyro + Accel) ở tần số 1000Hz.
- [ ] **Giai đoạn 2:** Tích hợp bộ lọc số thông thấp **PT1/Biquad Notch** và thuật toán **Mahony AHRS Quaternion 4D**.
- [ ] **Giai đoạn 3:** Xây dựng bộ điều khiển góc bay phân tầng **Cascaded PID** (Rate Loop + Attitude Loop).
- [ ] **Giai đoạn 4:** Thiết kế ma trận trộn ga **Quad-X Mixer** và cấu hình Timer PWM 400Hz ra các cổng AUX 1-4.
- [ ] **Giai đoạn 5:** Đóng gói giao thức **MAVLink 2.0** kết nối trạm mặt đất QGroundControl và chế độ Offboard ROS 2.

---

## 📄 Bản Quyền & Giấy Phép (License)
Dự án được phát hành dưới giấy phép **GPLv3 / Apache 2.0** tương thích với các thành phần của ChibiOS và PX4 Bootloader.
