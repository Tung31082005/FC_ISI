# Pixhawk 2.4.8 (FMUv3) - ChibiOS 21.11 RTOS Baseline

[![Platform](https://img.shields.io/badge/Board-Pixhawk%202.4.8%20(FMUv3)-blue.svg)]()
[![MCU](https://img.shields.io/badge/MCU-STM32F427VIT6%20168MHz-red.svg)]()
[![RTOS](https://img.shields.io/badge/RTOS-ChibiOS%2FHAL%2021.11.x-orange.svg)]()
[![Toolchain](https://img.shields.io/badge/Toolchain-GCC%209.3.1%20Arm-green.svg)]()

> **Nhánh móng chuẩn (Baseline Branch):** Nhánh này đóng băng toàn bộ cấu hình nền tảng Hệ điều hành thời gian thực (RTOS) **ChibiOS 21.11.x** và lớp trừu tượng phần cứng (HAL) cho bo mạch **Pixhawk 2.4.8 (STM32F427VIT6)**. Đây là mốc tham chiếu ổn định tuyệt đối (Golden Baseline) để phục vụ phát triển các tầng driver cảm biến và thuật toán tự hành tiếp theo.

---

## ⚡ Các Tính Năng Đã Hoàn Thiện Trong Baseline Này

1. **Nhân RTOS ChibiOS/RT 21.11.x:**
   - Bộ lập lịch đa nhiệm ưu tiên cao (**Preemptive Real-time Scheduler**), độ trễ chuyển ngữ cảnh (context switch) cực thấp ($< 1\mu\text{s}$).
   - Quản lý đồng hồ hệ thống `SysTick` và các hàm định thời `chThdSleepMilliseconds()`.

2. **Cấu Hình Xung Nhịp STM32F427 Chuẩn Xác Tuyệt Đối:**
   - Sử dụng thạch anh ngoài **HSE = 24.000 MHz** trên bo Pixhawk.
   - Bộ nhân chia tần PLL: $M=24, N=336, P=2, Q=7 \implies \text{SYSCLK} = 168\text{ MHz}$, xung **USB OTG FS = đúng $48.000\text{ MHz}$**.

3. **Bảo Vệ Phần Cứng Khỏi Lỗi Silicon Errata (ES0206):**
   - Vi điều khiển STM32F427 revision A/Y có lỗi phần cứng trên bộ đệm đọc trước bộ nhớ (Flash Prefetch Buffer) gây HardFault khi chuyển xung nhịp.
   - Đã cấu hình tắt triệt để `STM32_DISABLE_FLASH_PREFETCH` trong `mcuconf.h` và `hal_lld.c`.

4. **Tương Thích Tuyệt Đối Với PX4 Bootloader v5:**
   - Linker script `firmware/ld/pixhawk_fmuv3.ld` đặt điểm nạp Flash tại offset **`0x08004000`** (sau 16KB bootloader).
   - Đóng gói file `.bin` thành định dạng chuẩn **`.px4` (Board ID: 9)** bằng script `tools/make_px4.py`.
   - Có thể nạp firmware trực tiếp qua cáp Micro-USB mà không cần nạp bằng mạch nạp ST-Link và không sợ làm hỏng bootloader gốc.

5. **Driver Cổng USB Ảo (CDC-ACM Virtual COM Port):**
   - Định tuyến vào cổng phần cứng **USB OTG1 (Full Speed)** trên chân `PA11 (DM)` và `PA12 (DP)`.
   - Cơ chế tự động ngắt kết nối mềm rồi kết nối lại bus (`usbDisconnectBus` $\rightarrow$ 1000ms $\rightarrow$ `usbConnectBus`) giúp máy tính tự động nhận diện lại cổng COM ổn định mỗi khi khởi động lại mà không cần rút cáp.

6. **Đèn Chẩn Đoán Nhịp Tim Hệ Thống (FMU B/E LED):**
   - Đèn LED kết nối với chân **PE12** của STM32F427 theo cấu hình cực tính Open-Drain, Active-LOW.
   - Luồng độc lập `blinker` chớp tắt đều đặn ở tần số **1 Hz** (500ms sáng / 500ms tắt) để quan sát trực quan trạng thái hoạt động của hệ điều hành.

---

## 📂 Bản Đồ Mã Nguồn Của Nhánh

```text
Flight-Controller/
├── chibios/                 # Bộ nguồn RTOS ChibiOS 21.11.x (Kernel, HAL, Port STM32F4xx)
├── firmware/                # Mã nguồn dự án firmware ChibiOS
│   ├── board/               # Ánh xạ chân phần cứng bo mạch (board.h, board.c, board.mk)
│   ├── cfg/                 # Cấu hình nhân RTOS & vi điều khiển (chconf.h, halconf.h, mcuconf.h)
│   ├── ld/                  # Linker script nạp qua PX4 Bootloader (pixhawk_fmuv3.ld)
│   ├── src/                 # Mã nguồn chính:
│   │   ├── main.c           # Luồng Blinker 1Hz và luồng truyền Heartbeat USB COM
│   │   ├── usbcfg.c/.h      # Driver USB CDC-ACM Virtual COM Port
│   └── Makefile             # Makefile chuẩn ChibiOS tích hợp GCC 9.3 & LTO
├── tools/                   # Bộ công cụ tiện ích nạp & kiểm tra
│   ├── make_px4.py          # Đóng gói binary .bin thành file chuẩn .px4 (Board ID: 9)
│   ├── px4_uploader.py      # Tiện ích giao tiếp với Bootloader Pixhawk để flash ROM
│   └── test_serial_bidirectional.py # Script kiểm tra truyền nhận dữ liệu cổng COM
├── build.bat                # Script 1-click biên dịch firmware sang file .px4
├── upload.bat               # Script 1-click quét cổng và nạp firmware vào Pixhawk
└── README.md                # Hướng dẫn chi tiết nhánh Baseline
```

---

## 🛠️ Hướng Dẫn Biên Dịch & Nạp

### 1. Biên dịch:
```cmd
build.bat
```
Output tạo ra: `firmware/build/Pixhawk_ChibiOS.px4` (dung lượng Flash cực nhẹ: ~13.4 KB).

### 2. Nạp vào bo mạch Pixhawk 2.4.8:
Cắm cáp USB vào máy tính và chạy:
```cmd
upload.bat
```

### 3. Kiểm tra kết quả:
- **Đèn LED PE12:** Nhấp nháy đều đặn nhịp 1 giây.
- **Cổng COM ảo trên máy tính:** Mở cổng COM tương ứng (ví dụ `COM38`) ở tốc độ `115200 baud` để thấy luồng bản tin Heartbeat thời gian thực:
  ```text
  [PIXHAWK CHIBIOS] Heartbeat #1 | Uptime: 1000 ms
  [PIXHAWK CHIBIOS] Heartbeat #2 | Uptime: 2000 ms
  ```
