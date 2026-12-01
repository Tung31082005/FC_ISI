# FLIGHT-CONTROLLER - CODEBASE MEMORY & CONTEXT MAP

## 1. Tổng Quan & Công Nghệ (Project Overview)
- **Mục tiêu dự án:** Nghiên cứu, thiết kế phần cứng mạch điều khiển bay (Flight Controller Unit - FCU) và phát triển ngăn xếp phần mềm tự hành thời gian thực cho máy bay không người lái (UAV).
- **Hệ điều hành thời gian thực (RTOS Stack):** **ChibiOS 21.11.x (ChibiOS/RT + ChibiOS/HAL)** - Ngăn xếp RTOS siêu nhẹ, thời gian chuyển đổi ngữ cảnh < 1 microsecond, cơ chế DMA tự động, được tin cậy trên hàng triệu máy bay thương mại qua ArduPilot.
- **Phần cứng mục tiêu:** **Pixhawk 2.4.8** (Chuẩn FMUv2/v3):
  - MCU chính: **STM32F427VIT6** (ARM Cortex-M4 168MHz, 2MB Flash, 256KB RAM).
  - Crystal HSE: **24.000 MHz** -> SYSCLK 168MHz, 48MHz USB OTG FS chính xác tuyệt đối.
  - Bộ nạp Bootloader: PX4 Bootloader v5 (`Board ID: 9`, nạp từ địa chỉ `0x08004000`).
  - Đèn chẩn đoán FMU B/E: **PE12** (Open-Drain, Active LOW).
  - Cổng USB CDC-ACM ảo: STM32 OTG_FS (PA11 DM, PA12 DP, PA9 VBUS).
  - Cảm biến tích hợp:
    - IMU chính: **MPU-6000** (SPI1, CS: PC2, DRDY: PD15 @ 1000Hz).
    - La bàn số chính: **iSentek IST8310** (I2C2, Địa chỉ 0x0E @ 10Hz) / Cảm biến phụ: LSM303D (SPI1).
    - Barometer: **MEAS MS5607 / MS5611** (SPI1, CS: PD7, tự động nhận diện @ 50Hz).
    - Con quay hồi chuyển phụ: ST L3GD20H (Gyro SPI1, CS: PC13).
    - Điều khiển nguồn cảm biến: **PE3** (`LINE_VDD_3V3_SENSORS_EN`, Power-cycle reset).
  - Cổng động cơ: AUX OUT 1-6 (TIM1/TIM4 STM32F427 xuất PWM/DShot trực tiếp).
  - Cổng truyền thông: TELEM1 (USART2), TELEM2 (USART3), GPS (UART4), RC IN (USART1/TIM).
- **Toolchain biên dịch:** GNU Arm Embedded Toolchain 9-2020-q2-update (GCC 9.3.1 tại `C:\Users\TungNguyen\px4-toolchain\bin`) + GNU Make.

---

## 2. Bản Đồ Mã Nguồn & Thư Mục (Repo Map)
- `AGENTS.md`: Tệp trí nhớ dự án cốt lõi (Context Map) cho Antigravity AI Agent.
- `HARDWARE.md`: Đặc tả toàn bộ linh kiện phần cứng Pixhawk 2.4.8 (Dual-MCU) và hệ thống UAV Quad-X.
- `build.bat`: Script 1-click biên dịch ChibiOS và tự động đóng gói binary sang file `.px4`.
- `upload.bat`: Script 1-click nạp firmware vào Pixhawk 2.4.8 qua USB Bootloader.
- `chibios/`: Mã nguồn nhân RTOS ChibiOS 21.11.x (Kernel, HAL, Port STM32F4xx).
- `firmware/`: Mã nguồn ứng dụng điều khiển bay cho Pixhawk 2.4.8:
  - `board/`: Cấu hình phần cứng bo mạch (`board.h`, `board.c`, `board.mk`) - Ánh xạ chân PE12 LED, HSE 24MHz, USB FS.
  - `cfg/`: Cấu hình hệ thống (`chconf.h`, `halconf.h`, `mcuconf.h` - Clock 168MHz, OTG1 FS, tắt Prefetch Buffer chống Silicon Errata ES0206; `ffconf.h`, `bouncebuffer.h` cho FatFS & SDIO DMA).
  - `ld/`: Linker script `pixhawk_fmuv3.ld` (Offset Flash `0x08004000`, 2032KB).
  - `src/`:
    - `math/`: Thư viện toán học UAV (vector, matrix, quaternion, fast math, geo WGS84/NED).
    - `filters/`: Thư viện lọc số (lowpass PT1, biquad butterworth, notch, median).
    - `drivers/`: Toàn bộ driver ngoại vi phần cứng (MPU6000, MS5611, IST8310, L3GD20, GPS, Battery, RC IN, Buzzer, RGB LED, PWM AUX, PX4IO, SD Card, FRAM, Param Mgr, USB CDC).
    - `estimation/`: Thuật toán ước lượng tư thế & trạng thái bay (`ahrs/`, `altitude/`, `position/`).
    - `control/`: Bộ điều khiển bay & ma trận động cơ (`attitude/`, `altitude/`, `position/`, `mixer/`, `navigation/`).
    - `safety/`: Giám sát an toàn & Arming supervisor (`safety.h/.c`).
    - `comms/`: Truyền thông telemetry, CLI shell & MAVLink (`cli`, `telemetry`, `mavlink/`).
    - `main.c`: Điểm khởi chạy ứng dụng, khởi tạo RTOS và các luồng thread.
  - `Makefile`: Makefile chuẩn ChibiOS tự động quét mã nguồn qua wildcard và tối ưu hóa GCC 9.3 LTO.
- `tools/`: Các công cụ nạp và đóng gói:
  - `make_px4.py`: Đóng gói file `.bin` thành file `.px4` (JSON + zlib compression, Board ID 9).
  - `px4_uploader.py`: Công cụ tự động quét cổng COM và giao tiếp với Bootloader Pixhawk để flash firmware.
  - `download_log.py`: Tiện ích 1-click tải log MicroSD trực tiếp qua cáp USB.
  - `parse_blackbox.py`: Giải mã file log nhị phân .BIN thành bảng dữ liệu .CSV.
  - `test_serial_bidirectional.py`: Script kiểm tra đọc/ghi cổng COM ảo.
  - `test_safety_buzzer_adversarial.py`: Script kiểm tra chéo (Adversarial Test) an toàn logic.
  - `test_concurrency_simulation.py`: Bộ kiểm thử mô phỏng đa luồng tải cao, xung đột bus SPI/I2C, DMA và Deadlock.
- `docs/`: Tài liệu báo cáo nghiên cứu và thiết kế kiến trúc:
  - `LAYER3_ESTIMATION_ROADMAP.md`: Bản thiết kế chi tiết Tầng 3 (State Estimation & Sensor Fusion) gồm 4 cột mốc bay và 7 mục lớn.
  - `PX4_VS_OUR_ARCHITECTURE_COMPARISON.md`: Báo cáo so sánh toàn diện giữa kiến trúc PX4 Autopilot và kiến trúc Flight-Controller (ChibiOS Native).
  - 22 nguồn học liệu nghiên cứu chuyên sâu từ NotebookLM.
- `scripts/`: Các script mô phỏng thuật toán không gian (Quaternion, Dynamics, Mahony AHRS, Cascaded PID).
- `gcs/`: Trạm mặt đất hiệu năng cao Aero-Rust GCS (viết bằng Rust + eframe/egui 60FPS) thay thế hoàn toàn bản Web cũ:
  - Hiển thị CAD Airframe 2D/3D, Artificial Horizon PFD, La bàn Compass Rose, bộ lọc vi sai thời gian thực.
  - Tích hợp Motor Bench Test Panel và ESC Calibration Wizard chuẩn QGroundControl.
  - Tích hợp Interactive CLI Terminal Shell kết nối trực tiếp Pixhawk 2.4.8 qua USB CDC-ACM.

---

## 3. Kiến Trúc Lập Trình ChibiOS trên Pixhawk 2.4.8

### 3.1. Các luồng (Threads) cốt lõi trong hệ thống:
1. **Heartbeat / Safety Blinker Thread (Priority: NORMALPRIO + 10):**
   - Tần số: 1 Hz (500ms sáng, 500ms tắt qua PE12).
   - Đảm bảo hệ điều hành và scheduler không bao giờ bị deadlock.
2. **RGB LED Animation Thread (Priority: NORMALPRIO - 2):**
   - Tần số: 50 Hz (I2C2 DMA điều khiển Toshiba TCA62724FMG tại địa chỉ `0x55`).
   - Tự động chạy POST (Red -> Green -> Blue) và hiển thị trạng thái bay (Breathing Cyan, Blinking, Solid, Rainbow).
3. **Fast Sensor & AHRS Thread (Priority: HIGHPRIO):**
   - Tần số: 500Hz - 1000Hz (SPI1 DMA đọc MPU-6000 -> Lọc PT1 -> Thuật toán Mahony AHRS).
4. **Attitude & Rate PID Controller Thread (Priority: HIGHPRIO - 1):**
   - Tần số: 400Hz (Cascaded PID -> Mixer -> PWM Timer AUX 1-4).
5. **Altitude & Barometer Thread (Priority: NORMALPRIO + 5):**
   - Tần số: 50Hz (SPI1 đọc MS5611 -> Kalman Filter ước lượng độ cao $z, v_z$).
6. **Telemetry / USB CDC / MAVLink Thread (Priority: LOWPRIO):**
   - Tần số: 10Hz - 50Hz (Gửi Heartbeat, Attitude, VFR_HUD ra USB Virtual COM Port).
7. **Dual-UART Telemetry Subsystem (TELEM1 & TELEM2):**
   - TELEM1 (USART2 @ 57600 bps): Cổng UART thuần `SD2`, tự động stream telemetry ASCII song song với USB CDC, hỗ trợ các modem vô tuyến 3DR/SiK Radio.
   - TELEM2 (USART3 @ 57600 / 921600 bps): Cổng UART thuần `SD3`, hỗ trợ giao tiếp nhị phân hoặc text với Companion Computer / OSD.
8. **PX4IO Coprocessor Thread (Priority: NORMALPRIO + 2):**
   - Tần số: 50 Hz (Chu kỳ 20ms dùng `chThdSleepUntil`, độc lập hoàn toàn với USB).
   - Giao tiếp USART6 @ 1.5 Mbps với STM32F100.
   - Xuất PWM 8 kênh MAIN OUT (`PAGE_DIRECT_PWM`) và thu nhận 16 kênh RC IN (`PAGE_RAW_RCIN`) mỗi 20ms.
   - Đọc điện áp ray Servo `vservo_mv` và trạng thái công tắc an toàn Safety Switch mỗi 100ms.
   - Cung cấp cơ chế non-blocking (~50ns) cho bộ điều khiển bay.
8. **Direct Hardware PWM for AUX OUT 1-6:**
   - Điều khiển trực tiếp bởi phần cứng TIM1 (`PE14, PE13, PE11, PE9`) và TIM4 (`PD13, PD14`).
   - Ghi trực tiếp thanh ghi Timer CCR trong ~6ns, độ trễ pha bằng 0, không cần luồng riêng.
9. **GPS/GNSS Navigation Subsystem (Priority: NORMALPRIO + 3):**
   - Cổng UART4 (`PA0` TX, `PA1` RX với internal Pull-up) qua ChibiOS `SerialDriver SD4`.
   - Luồng nền `GPS_Thread`: Tần số cập nhật 5 Hz.
   - Bộ giải mã kép song song: U-blox UBX Binary (`UBX-NAV-PVT` 92 bytes, `UBX-NAV-POSLLH`, `UBX-NAV-STATUS`) và NMEA-0183 (`$GNGGA`, `$GNRMC`).
   - Tự động dò tìm tốc độ baud (Auto-baud `{38400 -> 9600 -> 115200 -> 57600}`) và gửi cấu hình `UBX-CFG-RATE` (5Hz) + `UBX-CFG-MSG`.
   - Thuật toán số học nhúng zero-heap, loại bỏ triệt để newlib syscalls và cấp phát động.

---

## 4. Quyết Định Kỹ Thuật Bắt Buộc (Do Not Break)
- **Clock Tree STM32F427 trên Pixhawk:**
  - Bắt buộc dùng `HSE = 24MHz`, `PLLM = 24`, `PLLN = 336`, `PLLP = 2` -> $SYSCLK = 168\text{ MHz}$.
  - USB OTG FS bắt buộc dùng `PLLQ = 7` -> $48\text{ MHz}$ chuẩn xác.
- **Silicon Errata ES0206 Protection:**
  - Bắt buộc định nghĩa `STM32_DISABLE_FLASH_PREFETCH = TRUE` trong `mcuconf.h`. Bộ đệm Prefetch của STM32F427 có lỗi phần cứng gây HardFault khi chuyển xung nhịp nếu không tắt.
- **Bootloader Memory Offset:**
  - Vùng nhớ Flash ứng dụng bắt buộc đặt tại `0x08004000` (sau 16KB bootloader). Không bao giờ link từ `0x08000000` kẻo ghi đè bootloader.
- **USB CDC Driver:**
  - Pixhawk sử dụng `OTG1` (Full-Speed trên PA11/PA12), không dùng `OTG2` (High-Speed).
- **MPU-6000 Tần Số Lấy Mẫu & DLPF (1 kHz vs 8 kHz):**
  - Mặc định UAV Tự Hành: Bật DLPF (`CONFIG = 0x01`), Gyro & Accel đồng bộ $1000\text{ Hz}$ ($1\text{ kHz}$), lọc rung cánh quạt $188\text{ Hz}$.
  - Chế độ FPV siêu tốc (nếu cần): Tắt DLPF (`CONFIG = 0x00`), Gyro vọt lên $8000\text{ Hz}$ ($8\text{ kHz}$, trễ $0.98\text{ ms}$), Accel $1000\text{ Hz}$. Cần bộ lọc notch phần mềm trên STM32.

---

## 5. Kế Hoạch Thực Hiện Tiếp Theo (Roadmap)
- [x] Dọn dẹp sạch toàn bộ các file rác PX4 và mã nguồn thử nghiệm cũ.
- [x] Tải và thiết lập bộ nguồn ChibiOS 21.11.x chính thức.
- [x] Xây dựng cấu hình bo mạch Pixhawk 2.4.8 (Board, CFG, Linker script offset 0x08004000).
- [x] Tạo tiện ích 1-click `build.bat` và `upload.bat`.
- [x] Biên dịch thành công bản firmware ChibiOS đầu tiên (`Pixhawk_ChibiOS.px4`).
- [x] Nạp firmware lên bo mạch Pixhawk 2.4.8 thật để xác nhận đèn PE12 nhấp nháy 1Hz và PC nhận cổng COM ổn định (COM38).
- [x] Viết driver I2C2 điều khiển đèn LED RGB Toshiba TCA62724FMG trên nhánh `feat/led_rgb_driver` (Hỗ trợ POST Red-Green-Blue, Cyan Breathing, Rainbow, DMA non-blocking).
- [x] Chuẩn hóa driver RGB LED thành Subsystem Notification Service độc lập (`rgbled_set_status` cho Booting, Calibrating, Disarmed, Armed, Failsafe, Demo), giải phóng hoàn toàn `main.c` làm Master Supervisor.
- [x] Tích hợp driver SPI1 ChibiOS cho cảm biến MEMS MPU-6000 trên nhánh `feat/mpu6000_driver` (Xác thực WhoAmI 0x68, cấu hình 10.5MHz burst DMA 14-byte, bù bias tĩnh Gyro 500 mẫu, chuẩn hóa đơn vị SI m/s2 & rad/s).
- [x] Tách luồng thu thập dữ liệu IMU thời gian thực 1000Hz (`FastSensorThread` @ `HIGHPRIO`, đồng bộ ngắt phần cứng EXTI15 DRDY trên `PD15`, đồng hồ định thời vi giây phần cứng 1µs ARM DWT `hrt_micros`, bộ lọc gói tin rác 0x00/0xFF và cơ chế tự động khôi phục bus `mpu6000_recover_bus`).
- [x] Xây dựng driver SPI1 cho cảm biến khí áp kế MS5611 / MS5607 trên nhánh `feat/ms5611_baro` (CS PD7, AN520 CRC4, bù nhiệt bậc 2 số nguyên 64-bit, tự động nhận diện chip MS5607/MS5611, luồng độc lập `AltitudeThread` @ 50Hz, chuẩn Layer 2 Hardware Driver thuần khiết xuất dữ liệu vật lý SI thô và snapshot nguyên tử `ms5611_get_data`).
- [x] Xây dựng driver I2C2 cho la bàn số iSentek IST8310 trên nhánh `feat/lsm303d_mag` (Địa chỉ 0x0E, xác thực WAI 0x10, lọc 16x AVGCNTL, chuyển đổi đơn vị SI Gauss/µT, bù trục xoay ROTATION_YAW_180, thiết kế chuẩn Layer 2 Hardware Driver thuần khiết, cung cấp API set/get hard-iron offset để Tầng 3 quản lý).
- [x] Xây dựng driver SPI1 cho con quay hồi chuyển phụ ST L3GD20 / L3GD20H trên nhánh `feat/l3gd20_gyro` (Hỗ trợ SPI Mode 3 10.5MHz, burst read 6-byte, chuẩn hóa SI rad/s & dps, bù góc xoay ROTATION_YAW_180, hiệu chuẩn bias tĩnh. Cơ chế Plug & Play tự động phát hiện: thực nghiệm xác nhận bo mạch clone 2.4.8 không hàn IC L3GD20/LSM303D (DNP), hệ thống bay chuẩn hóa kiến trúc Single-IMU với MPU-6000 @ 1000Hz).
- [x] Xây dựng driver SDIO 4-bit DMA cho khe thẻ nhớ MicroSD kết hợp FatFS R0.13c trên nhánh `feat/microsd_sdio` (Chạy DMA2 Stream 6 không xung đột SPI1, hỗ trợ ghi log chuyến bay Blackbox tốc độ cao 24MHz, thực nghiệm nhận diện thành công thẻ nhớ 4GB `SD:[OK,3833MB]`).
- [x] Xây dựng driver SPI2 DMA cho bộ nhớ tham số FRAM Cypress FM25V02A 32KB trên nhánh `feat/fram_fm25v02a` (PB13 SCK, PB14 MISO, PB15 MOSI, PD10 CS @ 10.5MHz Mode 3 trên DMA1, thực nghiệm xác thực thành công chip thật `FRAM:[OK,FM25V02A (32KB)]`).
- [x] Xây dựng hệ thống quản lý tham số bay và dữ liệu Calib có mã hóa CRC32 trên FRAM (`param_mgr`).
- [x] Xây dựng hệ thống Blackbox Logger ghi dữ liệu bay tốc độ cao vào thẻ nhớ MicroSD qua Lock-free Ring Buffer FIFO 16KB và luồng `LoggerThread` 50Hz (`logger.h/.c`) kèm công cụ giải mã `tools/parse_blackbox.py`.
- [x] Tích hợp bộ lệnh Mini-CLI shell qua USB CDC (`cli.h/.c`) hỗ trợ `sd_info`, `log_list`, `log_dump`, `log_delete`, `param_list` và tiện ích 1-click `tools/download_log.py` tải log trực tiếp qua cáp USB.
- [x] Xây dựng driver phần cứng Direct PWM cho AUX OUT 1-6 trên TIM1 & TIM4 (`pwm_aux.h/.c`) đạt độ trễ pha bằng 0, khởi động mặc định ở 900µs.
- [x] Xây dựng driver giao tiếp nhị phân với chip phụ PX4IO STM32F100 trên USART6 @ 1.5 Mbps (`px4io.h/.c`), tích hợp luồng RTOS độc lập `PX4IO_Thread` @ 50Hz (20ms) quản lý 8 kênh MAIN OUT và 16 kênh RC IN, chạy độc lập từ lúc boot không phụ thuộc USB.
- [x] Mở rộng bộ lệnh Mini-CLI (`io_info`, `safety_on`, `safety_off`, `aux_test`, `main_test`, `reboot`) và kiểm tra thực nghiệm thành công trên phần cứng Pixhawk 2.4.8 thật (`IO:[OK,v5.2,SAFE,0.0V,50Hz]`).
- [x] Xây dựng driver phần cứng thuần UART cho hai cổng TELEM1 (USART2) & TELEM2 (USART3) trên ChibiOS (SD2/SD3) kèm bộ lệnh chẩn đoán CLI (telem_info, telem_test, telem_baud).
- [x] Xây dựng bộ giải mã tín hiệu tay điều khiển RC IN qua chip phụ PX4IO (`rc_input.h/.c`) hỗ trợ chuẩn hóa stick [-1.0, 1.0], deadband +/-20us, switch 3 vị trí, phát hiện mất sóng failsafe timeout 500ms và lệnh CLI `rc_info`.
- [x] Xây dựng driver giám sát pin và nguồn điện POWER qua ADC1 DMA2 (`battery.h/.c`) trên PA2 (Volt), PA3 (Current), PA4 (5V Rail), xác thực phần cứng qua chân PB5 (LTC4417 !VDD_BRICK_VALID) chống điện áp ảo khi cắm cáp USB, tự động nhận diện cell LiPo (2S-6S), tính SoC %, đếm dung lượng tiêu thụ Coulomb counter (mAh) và lệnh CLI `batt_info`.
- [x] Xây dựng driver định vị vệ tinh GPS/GNSS trên UART4 (SD4 @ PA0/PA1) trên nhánh `feat/gps_driver` hỗ trợ đồng thời giải mã UBX binary (NAV-PVT, POSLLH, STATUS) & NMEA-0183 ASCII (GGA, RMC), tự động dò baud rate (38400/9600/115200) và lệnh CLI `gps_info`.
- [x] Kích hoạt bus phần cứng I2C1 ngoại vi (`PB8/PB9`) và xây dựng công cụ I2C Auto-Scanner (`src/drivers/i2c_bus.h/.c`) quét tự động các thiết bị I2C ngoại vi (La bàn GPS QMC5883L/HMC5883L/IST8310) qua lệnh CLI `i2c_scan`.
- [x] Xây dựng driver la bàn ngoài Honeywell HMC5883L trên bus I2C1 ngoại vi (`hmc5883l.h/.c`), tích hợp kiến trúc Dual-Magnetometer: hỗ trợ la bàn ngoài làm Primary Compass chống nhiễu từ động cơ và dự phòng IST8310 nội bộ, lệnh CLI `mag_info`.
- [x] Xây dựng hệ thống cấu hình tham số theo phong cách QGroundControl (`QGC Parameters Form`):
  - Firmware (`param_mgr.h/.c`, `cli.c`, `main.c`): Mở rộng bảng tham số với cấu hình la bàn thủ công (`CAL_MAG_PRIO`, `CAL_MAG_ROT`, `CAL_MAG0_EN`, `CAL_MAG1_EN`, `CAL_MAG0_XOFF`..`ZOFF`), bổ sung bộ lệnh CLI `param_get`, `param_set`, `param_reset`, xuất định dạng nhãn máy `[PARAM_VAL]`, xóa bỏ ép cứng tự động để tuân thủ 100% tham số người dùng chọn từ FRAM.
  - Aero-Rust GCS (`gcs/src/param.rs`, `ui/param_view.rs`, `ui/app.rs`): Xây dựng giao diện Tab 4 `PRM` chuẩn QGC gồm cây danh mục (`All`, `Sensors / Compass`, `Attitude PID`, `Rate PID`, `Safety & Battery`), thanh tìm kiếm thời gian thực, ComboBox dropdown cho enum/boolean, ô nhập số kèm nút `Set` / `Default`, các nút `🔄 Refresh from FC`, `💾 Save to FRAM`, `⟲ Defaults`, và tích hợp lối tắt từ ngăn kéo `CFG`.
- [x] Xây dựng driver còi báo hiệu Piezo Buzzer / Alarm trên `PA15` (`TIM2_CH1` PWM @ 1MHz) kết hợp luồng nền bất đồng bộ `BuzzerThread` (`src/drivers/buzzer.h/.c`) và giải phóng `TIM2` bằng cách chuyển System Timer ChibiOS sang `TIM5`.
- [x] Xây dựng module Giám sát An toàn & Arming Supervisor (`src/safety/safety.h/.c` - Tầng 5) tích hợp công tắc an toàn vật lý PX4IO PB5/PB13 qua USART6, cần gạt RC CH5, 5 chốt chặn Pre-Arm checks (Safety Switch, IMU health, RC link, Throttle min, Battery), cơ chế tự động Failsafe khi mất sóng RC và đồng bộ trạng thái trực quan với RGB LED & Còi Buzzer.
- [x] Rà soát an toàn tĩnh 21 file mã nguồn (`firmware_safety_audit.md`) và kiểm định xung đột đa luồng 100% không deadlock (`test_concurrency_simulation.py`). Sửa 7 lỗi rủi ro (giải phóng mutex bus SPI1 MPU6000, kiểm tra reply code PX4IO, telemetry độc lập USB, ngưỡng 2S LiPo, phòng vệ UB unpack UBX, timeout ghi Blackbox chống nghẽn ring buffer).
- [ ] **Triển khai Tầng 3 (State Estimation & Sensor Fusion)** - Xem chi tiết tại [LAYER3_ESTIMATION_ROADMAP.md](file:///d:/Project/UAV/Flight-Controller/docs/LAYER3_ESTIMATION_ROADMAP.md):
  - [x] **Mục 1 (Toán học):** Thư viện số học nhúng Quaternion (chuẩn NED/FRD), FPU phần cứng VSQRT và cơ chế tự phục hồi số học Sanity Recovery (`src/math/quaternion.h/.c`, `fast_math.h/.c`). Đã kiểm chứng 10,000 ca test sai số $< 10^{-5}$ rad, tích hợp lệnh CLI `math_test` đo chu kỳ DWT thực tế trên phần cứng.
  - [x] **Mục 2 (Bộ lọc số):** Chuỗi lọc Gyro trễ thấp ($\le 4.1\text{ms}$) cho Rate PID xuất AUX 1-6 (PT1 exact -3dB, Notch 180Hz Q=3.0); chuỗi Biquad Transposed DF-II 30Hz cho Accel gạt rung $> 25\text{dB}$; Median Baro 5 mẫu gạt gai 100% (`src/filters/`). Tích hợp lệnh CLI `filter_test` đo suy hao thực tế. Hoàn tất 100% Cột mốc 1.
  - [x] **Mục 3 (AHRS Tư thế @ 1000Hz):** Mahony AHRS đồng bộ ngắt IMU DRDY ngoài ISR, đo chu kỳ thật $\Delta t$, cổng gia tốc kép ($w_{\text{norm}} \cdot w_{\omega}$), khóa học bias ($\|\mathbf{\omega}\| < 10^\circ/\text{s}$), Seqlock và cờ trạng thái `ahrs_state_t` (`src/estimation/ahrs/`). Đã tích hợp vào luồng 1000Hz MPU-6000 với chuẩn xoay PX4 ROTATION_YAW_270, chuỗi lọc Accel Biquad 30Hz, xuất Telemetry ATT 50Hz ra USB/TELEM và đồng bộ mô hình 3D/PFD trên Aero-Rust GCS 60FPS. Đo kiểm phần cứng thực tế đạt 1.15% CPU load (1946 cycles ~ 11.58µs), lệnh CLI att & ahrs_test PASS 100%.
  - [x] **Mục 4 (La bàn & Hướng bay):** Khởi tạo tư thế qua ma trận DCM trực tiếp (`mahony_ahrs_init_from_accel_mag`), thuật toán chiếu sai số Heading-Only (`mahony_ahrs_update_mag`) cách ly hoàn toàn Roll/Pitch khỏi dị thường từ trường, cơ chế Zero-Order Hold (ZOH) giữ lực phản hồi giữa các nhịp la bàn 10-50Hz và IMU 1000Hz, gạt bỏ dị thường từ tính Mag Anomaly Rejection (> 35% nominal Earth field), hỗ trợ Dual-Mag Failover (HMC5883L primary / IST8310 fallback). Đã kiểm chứng 6 ca test đối kháng (`test_heading_fusion.py`) và kiểm thử đa luồng (`test_concurrency_heading.py`) PASS 100%. Thực nghiệm bo mạch Pixhawk 2.4.8 thật: góc Yaw khóa cứng tại hướng Bắc (358° ~ 0°) và hướng Đông (090°), tốc độ trôi tĩnh 0.0°/s. Ghi nhận độ lệch ~17° so với iPhone là do chưa bù sắt cứng Hard-Iron (sẽ chuẩn hóa qua Wizard Calib 6 hướng).
  - [x] **Mục 5 (Độ cao & Vận tốc leo):** Khử trọng lực NED ($a_{z,n} = R_{3\cdot}a + g$), bộ lọc quán tính bổ sung 3-State ($z, v_z, a_{\text{bias}}$) chuẩn Butterworth ($\omega_0 = 1.5\text{ rad/s}, K_1 = 4.5, K_2 = 6.75, K_3 = 3.375$) nhân $\Delta t_{\text{baro}}$, kiến trúc Single-Writer luồng IMU 1000Hz triệt tiêu rủi ro tranh chấp dữ liệu, vùng chết Ground Effect một chiều khi hạ cánh, Seqlock lock-free (`src/estimation/altitude/altitude_kf.h/.c`). Đã kiểm chứng 6 bài test đối kháng (`test_altitude_kalman.py`) PASS 100%. Thực nghiệm phần cứng Pixhawk 2.4.8: Predict FPU chỉ tốn 97 cycles (~577ns, CPU load 0.05%), Seqlock 1000/1000 atomic reads OK, lệnh CLI `alt` và `alt_test` PASS.
  - [x] **Mục 6 (Vị trí phẳng NED):** GPS `int32_t` $10^{-7\circ}$ đổi sang mét phẳng NED (WGS84 bán kính $R_m, R_p$), lọc quán tính ngang 6-State dung hợp vận tốc Doppler GPS trực tiếp từ `UBX-NAV-PVT`, đệm trễ History Ring Buffer 250ms (giảm sai số bay vòng từ 1.48m xuống 0.017m), Innovation gate 5.0m, Failsafe mất GPS 3.0s (`src/estimation/position/position_kf.h/.c`). Đã kiểm chứng 6 bài test đối kháng (`test_position_kalman.py`) PASS 100%. Thực nghiệm phần cứng Pixhawk 2.4.8: Predict FPU chỉ tốn 215 cycles (~1.28µs, CPU load 0.12%), Update GPS tốn 203 cycles, Seqlock 1000/1000 atomic reads OK, lệnh CLI `pos` và `pos_test` PASS.
  - [x] **Mục 7 (Đồng bộ GCS, Blackbox Logging & Failsafe):** Ghi log Gyro thô/lọc 1000Hz qua ring buffer không chặn luồng (`LOG_TYPE_FAST_IMU`), bảo vệ lật đổ Failsafe debounce 500ms (kiểm tra chéo $|\omega| < 300^\circ/\text{s}$ và clipping shield), đồng bộ Telemetry phân tầng (25Hz ATT, 20Hz ALT, 10Hz POS, 5Hz SYS) tối ưu băng thông baud 57600 và thuật toán Slerp 60FPS mượt mà trên GCS. Đã kiểm chứng 5 ca test đối kháng (`test_dynamic_safety_telemetry.py`) và kiểm định đa luồng (`test_concurrency_safety.py`) PASS 100%. Thực nghiệm bo mạch Pixhawk 2.4.8: lệnh CLI `safety_test` PASS. Đóng gói hoàn tất 100% Tầng 3.
- [x] **Triển khai Tầng 4 (Flight Control Stack & Airframe Mixer)** - Xem chi tiết tại [LAYER4_CONTROL_ROADMAP.md](file:///d:/Project/UAV/Flight-Controller/docs/LAYER4_CONTROL_ROADMAP.md):
  - [x] **Mục 1 (Thuật toán PID Nâng Cao):** Anti-Windup kẹp tích phân có điều kiện, vi phân trên phản hồi (Derivative on Measurement chống Setpoint Kick), lọc thông thấp PT1 D-term, Feed-Forward ($K_{\text{ff}}$) (`src/control/pid.h/.c`). Đã kiểm chứng 5 ca test đối kháng (`test_pid_controller.py`) PASS 100%. Lệnh CLI `pid_test` tích hợp hoàn tất.
  - [x] **Mục 2 (Rate Controller @ 1000Hz):** Vòng lặp trong kiểm soát vận tốc góc $[p, q, r]$ đồng bộ ngắt IMU 1000Hz (`src/control/attitude/rate_control.h/.c`). Tách biệt khí động học Roll/Pitch (full PID) và Yaw (Kp cao, Kd=0 chống rít motor), cơ chế khóa tích phân mặt đất Ground freeze (`in_air == false`), kẹp mô-men $[-1.0, 1.0]$. Đã kiểm chứng 5 ca test đối kháng (`test_rate_controller.py`) PASS 100% và lệnh CLI `rate_test` đạt ~180 cycles FPU (~0.11% CPU).
  - [x] **Mục 3 (Angle / Attitude Controller @ 250Hz):** Vòng lặp ngoài kiểm soát góc nghiêng bằng Quaternion sai số $\mathbf{q}_{\text{err}} = \mathbf{q}^{-1} \otimes \mathbf{q}_{\text{sp}}$, quy tắc đường đi ngắn nhất ($q_{\text{err}, w} \ge 0$), kẹp góc nghiêng tối đa $45^\circ$, và hàm căn bậc hai Square Root Controller ($\sqrt{2 a_{\max} |e|}$) chống bão hòa quán tính xoay (`src/control/attitude/attitude_control.h/.c`). Đã kiểm chứng 5 ca test đối kháng (`test_attitude_controller.py`) PASS 100%, tích hợp lệnh CLI `att_ctrl_test`.
  - [x] **Mục 4 (Ma trận động cơ Quad-X Mixer):** Ánh xạ mô-men $[T, L, M, N]$ ra 4 động cơ, thuật toán Dynamic Desaturation bảo toàn lực điều khiển góc khi kịch ga ($u_{\max} > 1.0$), nâng sàn ga AirMode ($u_{\min} < 0.05$) khi hạ hết ga, và phân tầng ưu tiên Roll/Pitch trước Yaw (`src/control/mixer/mixer.h/.c`). Đã kiểm chứng 5 ca test đối kháng (`test_quad_mixer.py`) PASS 100%, tích hợp lệnh CLI `mixer_test`.
  - [x] **Mục 5 (Altitude Hold PID @ 50Hz):** Vòng ngoài kiểm soát độ cao tĩnh và vận tốc leo tự động (`src/control/altitude/alt_control.h/.c`). Vùng chết cần ga $\pm 10\%$ tự động khóa độ cao, kẹp vận tốc leo $+2.5\text{m/s}$ và hạ $-1.5\text{m/s}$ chống xoáy quẩn Vortex Ring State, bù góc nghiêng khí động $1/\max(\cos\theta, \cos 45^\circ)$, chống bão hòa tích phân khi ở mặt đất. Đã kiểm chứng 5 ca test đối kháng (`test_alt_hold_controller.py`) PASS 100%, thực nghiệm Pixhawk đạt 200 cycles (~1.19µs, tải CPU 0.0059% @ 50Hz). Lệnh CLI `alt_ctrl_test` PASS 100%. Đóng gói hoàn tất 100% Tầng 4.
- [x] **Triển khai Phase 4B (Flight Loop Integration & Trạm Mặt Đất Aero-Rust GCS):**
  - [x] **Đồng bộ tham số FRAM & Radio Subsystem:** Mở rộng bảng danh mục 32 tham số bay (bổ sung danh mục Radio `CBRK_IO_SAFETY`, `RC_MAP_ARM_SW`, `RC_MAP_MODE_SW`, `RC_MAP_RTL_SW`, `RC_MAP_KILL_SW`, `RC_MAP_BEEP_SW`). Tự động tải thông số từ chip FRAM FM25V02A qua lệnh `param_list` ngay khi cắm cáp kết nối và liên kết trực tiếp với UI RadioMaster Pocket.
  - [x] **Lớp phủ làm mờ tương tác (QGroundControl Disconnected Scrim):** Xây dựng module `gcs/src/ui/overlay.rs` hiển thị lớp phủ làm mờ 88% và thẻ thông báo kính mờ `○ VEHICLE NOT CONNECTED` trên toàn bộ các trang HUD, MOT, PRM, RC khi chưa kết nối; tự động giải phóng giao diện và stream dữ liệu 1000Hz ngay khi kết nối thành công.
  - [x] **Cụm kết nối Top Bar thông minh:** Tự động quét và nhận diện cổng COM trong nền, tích hợp hộp Port & Baud thu gọn, loại bỏ thanh trạng thái đỏ rườm rà. Khi kết nối thành công, tự động khóa an toàn ComboBox và hiển thị huy hiệu phi hành `● CONNECTED • 1000Hz` kèm nút ngắt kết nối dứt khoát `[ ✕ DISCONNECT ]`.
  - [x] **Cơ chế thanh trượt xác nhận an toàn (Slide to Arm / Slide to Disarm):** Hợp nhất nút Dừng Khẩn Cấp `⛔ E-STOP` vào cụm Arm/Disarm, tích hợp thanh trượt kéo xác nhận $\ge 90\%$ (`SLIDE TO ARM ❯❯` / `SLIDE TO DISARM ❯❯`) kèm tự động phục hồi về 0% và timeout 8s chống chạm nhầm cánh quạt.
  - [x] **Kiểm định chất lượng phần mềm:** Vượt qua 11/11 bài unit test Cargo nội bộ và 100% kiểm thử đối kháng `tests/test_fram_sync_adversarial.py`. Đã commit và đồng bộ thành công lên nhánh Git `feat/phase4b_flight_loop_integration`.
- [x] **Triển khai Phase 4C (PX4 Calibration, Flight Hardening & Host-SIL - nhánh `feat/px4_calib_flight_hardening`, `app/dev`, `app/feat/calib` đã merge vào `base_dev`):**
  - [x] **Chuẩn hóa hệ trục FRD & Mixer:** Sửa `ist8310.c` (`raw_x = -raw_x`, giữ `+Y/+Z` chuẩn bàn tay phải hết trôi Yaw khi nghiêng Pitch/Roll); đồng bộ `mixer.c` (`M1/M2 CW, M3/M4 CCW` khớp tab `MOT`, `PWM_PULSE_IDLE = 1080 µs`); sửa cực tính stick Pitch `-rc->pitch` và bỏ biến `static` shadowing Yaw trong `flight_controller.c`.
  - [x] **Lọc nhiễu & Đồng bộ PID:** Tách luồng `PT1 80 Hz` cho Gyro vào Rate PID (`mpu6000.c`), giảm `Ki` mặc định (`0.05`) và nối đồng bộ trực tiếp `MC_*` từ FRAM (`flight_controller_sync_params()`), tôn trọng `MC_MAX_ANG`.
  - [x] **Sửa lỗi Pin & Baro:** Sửa `battery.c` phân biệt ngưỡng pack (`> 5V`) vs cell (`<= 5V`) cho pin 4S; thêm chuỗi `Median 5 + PT1 3 Hz` cho MS5607 và tự bám mặt đất `altitude_kf_track_ground()` khi Disarmed (`ms5611.c`, `altitude_kf.c`).
  - [x] **Calibration Wizard & GCS (`calib_view.rs`, `app.rs`, `param_view.rs`, `parser.rs`, `param.rs`):** Hoàn thiện Compass 6-Side (giữ mặt `0.5s`, tối thiểu `60` mẫu/mặt, 10/12 sector / 300°+, `RMS <= 0.06 G`, `R ∈ [0.15, 0.85] G`), Accel 6-Point (chờ tĩnh `1.0s`, `80` mẫu/mặt), Gyro PX4 Stillness (`cal_gyro` `1000` mẫu / `2.0s` + `CAL_GYRO0_*` + IWDG safe), bộ lọc nhiễu Pre-Calib, nút `📋 LOG` trên thanh chính, sửa parser `SAFETY:[ARMED,...]`, sửa layout tab `PRM` và trùng ID `RC_MAP_*` (`34..37`), sửa `logger_flush()` & `cmd_log_dump()` timeout.
  - [x] **Kiểm định:** `.\build.bat` (`158,084 bytes Flash`), `cargo test` (**19/19 PASS**), `Host-SIL` C runner (**8/8 PASS**).

- [x] **Nhánh `dev/thinh` (từ `base_dev` @ `f238eb4`): Lưu tham số MAVLink, đồng bộ baud, ALT_HOLD, tab TUN** - Chi tiết: [MAVLINK_PARAM_PERSISTENCE_AND_LINK.md](docs/MAVLINK_PARAM_PERSISTENCE_AND_LINK.md):
  - [x] **PARAM_SET bền vững:** RAM ngay lập tức, áp hiệu lực trong luồng main qua `mavlink_service_take_param_changes()` → `cli_apply_param()`, ghi FRAM trễ 500 ms gộp nhiều lệnh; `MAV_CMD_PREFLIGHT_STORAGE` 0=đọc lại (`param_reload()`), 1=ghi, 2=mặc định (0/2 bị DENIED khi ARMED).
  - [x] **Baud TELEM1 một nguồn duy nhất:** `shared/telem1_link.h` (`TELEM1_LINK_BAUD = 921600`, ESP32 RX buffer 4 KB) dùng chung cho firmware, `esp32_mavlink_wifi`, `esp32_diag`; ESP32 WiFi auto-baud khóa theo CRC MAVLink hợp lệ; `send_pkt()` không bao giờ gửi frame cụt (`tx_dropped`).
  - [x] **ALT_HOLD (port từ `fix/althold-telemetry`):** tích phân 6 m/s², gain PX4 `MPC_Z_*`, học `MPC_THR_HOVER`, đường cong ga, trim `SENS_BOARD_X/Y_OFF` + CLI `cal_level`, dt vòng ngoài đo thực, nâng cấp bảng FRAM giữ giá trị cũ.
  - [x] **GCS tab `TUN`:** đồ thị thời gian thực Roll/Pitch/Yaw (setpoint vs đáp ứng), p/q/r, motor M1-M4 (egui_plot), thanh chỉnh PID theo trục (Roll/Pitch/Yaw/Altitude) gửi `param_set` + `param_save`; dữ liệu từ USB `CTL:[...]` hoặc MAVLink `ATTITUDE_TARGET`/`SERVO_OUTPUT_RAW`.
  - [x] **Kiểm định:** build ARM sạch (170,760 B Flash), Host-SIL **11/11**, `cargo test` **25/25**, test auto-baud ESP32 (host stub) PASS.
- [x] **Nhánh `feat/jetson_imu_usb`: IMU Pixhawk thay Xsens cho VIO trên Jetson + Ethernet về PC** - Chi tiết: [JETSON_PIXHAWK_IMU_VIO.md](docs/JETSON_PIXHAWK_IMU_VIO.md):
  - [x] **Firmware `comms/imu_stream.c/.h`:** hook lock-free trong `FastSensorThread` 1 kHz (calib, body FRD), trung bình hộp N mẫu → 100/200/250/500/1000 Hz, timestamp DWT 64-bit giữa cửa sổ, gói nhị phân `A5 5A` + CRC16 qua USB CDC (micro-USB), lệnh CLI `imu_stream <hz>` có keep-alive 5 s (tự trả cổng cho GCS), tắt telemetry ASCII khi stream.
  - [x] **Jetson `companion/jetson/pixhawk_imu`:** parser tự đồng bộ, đồng bộ đồng hồ đường bao dưới + slew (stamp tăng đều), FRD→FLU giống Xsens, node ROS 2 `/imu/data` (`sensor_msgs/Imu`, `imu_link`) thay `xsens_mti_node`, udev `/dev/pixhawk_imu`.
  - [x] **Ethernet `companion/jetson/vio_link` + `companion/pc/vio_viewer.py`:** UDP pose x,y,z + quaternion, bản đồ điểm đặc trưng (REPLACE/APPEND, gộp voxel), ảnh feature JPEG; cầu ROS 2 cho VINS-Fusion/OpenVINS.
  - [x] **Kiểm định:** build ARM OK, `companion/tests` **13/13** (gồm chạy `imu_stream.c` thật trên host). Chưa thử trên phần cứng thật.
- [x] **Nhánh `feat/vio`: Thuật toán ISILAB VIO (MSCKF) chạy với IMU Pixhawk** - Chi tiết: [JETSON_PIXHAWK_IMU_VIO.md](docs/JETSON_PIXHAWK_IMU_VIO.md) mục 9:
  - [x] Đưa `vio_system` từ `23020889-netizen/VIO` (`jetson-nano-optimization` @ `1bff578`) vào `companion/jetson/vio/` (bỏ `models/`, driver Windows, docx/pdf).
  - [x] `imu_stream` protocol v2 (58 B): thêm tư thế Mahony AHRS (roll/pitch/yaw, cờ bit3) thay `rpy_deg` của Xsens; `PixhawkImuStream` cùng giao diện `ImuStream`; `--imu-source pixhawk` (mặc định), `--imu-rate`, sigma yaw 10°.
  - [x] `pc_link.py` + `--pc-host`: Ethernet UDP x,y,z + quaternion, bản đồ voxel, điểm đặc trưng KLT 3D, ảnh KLT → `companion/pc/vio_viewer.py`.
  - [x] Kiểm định: `companion/jetson/vio/tests` **41 passed / 3 skipped** (MSCKF thật + Pixhawk giả lập), `companion/tests` **13/13**, build ARM OK. Chưa thử phần cứng.
  - [x] **Xsens MTi-3 cắm thẳng USB vào Jetson (bỏ ESP32), nguồn IMU mặc định:** `companion/jetson/xsens_imu/` (Xbus: GoToConfig → SetOutputConfiguration 100 Hz → GoToMeasurement, SampleTimeFine 10 kHz → `DeviceClockSync`, hệ trục y hệt firmware ESP32 đảo X/Z), `vio_system/xsens_usb_stream.py`, `--imu-source xsens_usb` (mặc định), udev `/dev/xsens_imu` (VID 2639). Test **71 passed / 3 skipped**. Chi tiết: mục 10 của [JETSON_PIXHAWK_IMU_VIO.md](docs/JETSON_PIXHAWK_IMU_VIO.md). Chưa thử phần cứng.
  - [x] **Phân tích log thử nghiệm VIO đầu tiên (trôi 77 m + nhảy 26 m khi chỉ di chuyển ngắn) & chống trôi:** `MSCKF.end_frame()` chặn vận tốc khi > 1 s không có cập nhật camera, dừng ghi bản đồ; `--max-speed` (2 m/s), `--vision-timeout`, `--xsens-axes native|esp32`, log từng khung `vio_log.csv` + `tools/analyze_vio_log.py`; viewer PC vẽ 3D 2 Hz + blit ảnh 10 Hz (390 → 35 ms). Test **80 passed / 3 skipped**, `companion/tests` **14/14**. Chi tiết: mục 11 của [JETSON_PIXHAWK_IMU_VIO.md](docs/JETSON_PIXHAWK_IMU_VIO.md).
---

## 6. Kế Hoạch Tiếp Theo (Phase 5 - Autonomous Navigation & Flight Testing Readiness)
- [ ] **Mục 1: Position Hold Controller (Loiter Mode @ 50Hz):**
  - Tầng điều khiển vị trí ngang $x, y$ (NED) dựa trên EKF / Position KF.
  - Bộ điều khiển vận tốc PID ngang $v_x, v_y$ sinh ra góc nghiêng Roll/Pitch setpoint cho Attitude Controller.
- [ ] **Mục 2: Waypoint Navigation & Return-To-Launch (RTL Mode @ 10Hz):**
  - Quản lý tọa độ Home Position và trần bay an toàn Geofence.
  - Bộ điều hướng Waypoint Navigation chuẩn đường cong L1 / Acceptance Radius.
  - Trình tự RTL tự động: Khóa Heading -> Leo lên độ cao an toàn RTL ($15\text{m}$) -> Bay về Home -> Hạ cánh từ từ (Auto-Land) -> Disarm.
- [ ] **Mục 3: Calibration Wizard trên Aero-Rust GCS:**
  - [x] Hướng dẫn hiệu chuẩn cảm biến trực quan 6 hướng (Accel Calib 6-Point).
  - [x] Vòng xoay la bàn 360° (Compass 6-Side Kasa Sphere Fitting + 10/12 sector gate) & Gyro Stillness (`cal_gyro`) lưu trực tiếp vào FRAM.
  - [ ] Hiệu chuẩn hành trình tay điều khiển RC (Min/Trim/Max) & Level Horizon (`SENS_BOARD_*_OFF`).
- [ ] **Mục 4: Bench Test & Flight Readiness Checklist (Pre-Flight Ground Validation):**
  - [x] Kiểm tra an toàn bàn nâng cánh quạt (Prop-off Bench Test), Dynamic Tilt Test & Failsafe RC.
  - [ ] Đánh giá rung động Blackbox FFT (`LOG0144`/`LOG0145`) và tinh chỉnh bộ lọc Notch động.
  - [ ] Chuyến bay thử nghiệm hoàn chỉnh (Maiden Flight) ở chế độ STABILIZED / ALT_HOLD.
