# Pixhawk 2.4.8 kẹt bootloader sau khi nạp firmware FC_ISI: chẩn đoán không cần ST-Link

Áp dụng cho báo cáo "nạp thành công nhưng FMU B/E nháy nhanh, `26ac:0011` reboot vòng lặp khoảng 4.6 s, không bao giờ thấy `0483:5740`" (bản build GCC 14.2, nhánh `feat/vio` và `base_dev`).

## 1. Đã kiểm tra trên bản build (không cần phần cứng)
| Mục | Kết quả |
|---|---|
| Linker | Ứng dụng ở `0x08004000`, RAM `0x20000000` (192 KB) ✅ |
| Bảng vector đầu `.bin` | SP = `0x20001000`, Reset = `0x0800431d` (Thumb) ✅ |
| `_crt0_entry` | Ghi `VTOR = 0x08004000`, bật FPU (`CPACR`) **trước** `__early_init` và `main` ✅ |
| `make_px4.py` | `board_id = 9`, khớp bootloader ✅ |
| Thứ tự khởi động | USB chỉ bật **sau khoảng 1.2 s** (`usbDisconnectBus` + `sleep 1000 ms`). Đèn nháy 1 Hz chỉ bật sau `buzzer_init` |

→ Bạn **không thấy `0483:5740` và không thấy nháy 1 Hz**, nên firmware chết **rất sớm**: trong `__early_init` (cấu hình xung nhịp), `halInit`, `chSysInit`, hoặc trước USB.

→ Firmware đã từng chạy thật trên bo (`AGENTS.md`: nháy 1 Hz, COM38, các test CLI) khi **build bằng GCC 9.3.1**. Bản lỗi được build bằng **GCC 14.2.Rel1**. Đây là nghi phạm số 1.

→ Ngoài ra, `build.bat` có PATH ghi cứng `C:\Users\TungNguyen\px4-toolchain\bin` (máy của Tung). Trên máy khác, script lặng lẽ dùng GCC có sẵn trong PATH, dù vẫn in chữ "GCC 9.3". Script đã được sửa: giờ in đúng phiên bản thật và cảnh báo nếu GCC ≥ 11.

## 2. Bước 1: thử đúng toolchain (khoảng 10 phút, quyết định nhất)
1. Tải **GNU Arm Embedded Toolchain 9-2020-q2-update** (gói Windows `.zip`) hoặc **10.3-2021.10** từ trang Arm Developer, rồi giải nén.
2. Build và nạp bằng QGC (Custom firmware):
   ```bat
   set ARM_TOOLCHAIN=C:\gcc-arm-none-eabi-9-2020-q2-update\bin
   build.bat
   ```
   Script phải in `[INFO] Toolchain: GCC 9.3.1`. Nạp file `firmware\build\Pixhawk_ChibiOS.px4`.
3. Cách khác: nhờ người có toolchain 9.3 (Tung) build file `.px4` từ cùng commit rồi gửi cho bạn.

| Kết quả | Kết luận |
|---|---|
| FMU B/E nháy **1 Hz**, có `0483:5740` / cổng COM | Lỗi do **GCC 14.2**. Dùng GCC 9.3 hoặc 10.3 cho dự án và báo nhóm |
| Vẫn kẹt bootloader | Không phải do toolchain. Chuyển sang bước 2 |

## 3. Bước 2: build chẩn đoán bằng đèn LED (`BOOT_TRACE`)
```bat
build.bat trace
```
Trên Linux/Jetson: `./build.sh trace`. Nạp bằng QGC như thường.

Bản này **tắt watchdog (IWDG)**. Đèn FMU B/E (PE12) báo từng bước bằng cách nhấp nháy, dùng vòng lặp chờ nên **không phụ thuộc** bộ đếm thời gian của RTOS.

**Trình tự nháy sau khi bootloader nhảy vào firmware:**
1. **Sáng liên tục** trong lúc cấu hình xung nhịp (`stm32_clock_init`).
2. **Mã nguyên nhân reset lần trước:** nháy *dài* 0.7 s.
   - 1 lần dài: bật nguồn hoặc nút reset.
   - 2 lần dài: reset bằng phần mềm.
   - **3 lần dài: watchdog IWDG.**
3. **Các mốc khởi động:** N lần nháy *ngắn*, sau đó nghỉ 1.2 s.

| Mốc (số nháy ngắn) | Ý nghĩa |
|---|---|
| 1 | Đã vào `main()`, xung nhịp OK |
| 2 | `halInit()` OK |
| 3 | `chSysInit()` OK (nhân RTOS + tick TIM5) |
| 4 | `hrt_init` / `buzzer_init` / `safety_init` OK |
| 5 | USB đã kết nối. Lúc này `lsusb` phải thấy `0483:5740` |
| 6 | Cảm biến, SD, FRAM, PWM, PX4IO đã khởi tạo |
| 7 | Xong khởi động, vào vòng lặp chính (sau đó nháy 1 Hz bình thường) |

**Cách đọc:**
- **Đèn sáng mãi, không nháy:** kẹt trong `stm32_clock_init`. Thạch anh HSE 24 MHz hoặc PLL không khởi động được (thanh ghi clock của bootloader còn sót lại, hoặc phần cứng).
- **Không bao giờ sáng/nháy**, chỉ thấy nhịp nháy nhanh của bootloader: firmware không chạy tới `__early_init`. Kiểm tra lại file nạp và toolchain (GCC 14).
- **Dừng sau mốc N:** lỗi nằm trong đoạn code giữa mốc N và N+1 (xem `firmware/src/main.c`, tìm `BOOT_TRACE_STAGE`).
- **Bản trace chạy tới mốc 7, nhưng bản thường vẫn reboot vòng lặp:** **watchdog IWDG** reset vì vòng lặp chính bị chặn hơn 1 s. Lần khởi động sau sẽ thấy 3 lần nháy dài.

## 4. Bước 3: khi USB đã lên
- Gõ `boot_info` trong CLI (cổng COM hoặc tab CLI của app GCS). Dòng `Last Reset: 0x… IWDG-WATCHDOG / SOFTWARE / POWER-ON / NRST-PIN / BROWN-OUT` cho biết lần reset trước do đâu.
- Có ST-Link: gắn SWD, `break HardFault_Handler` hoặc `_unhandled_exception`, rồi xem `bt`. Bản build có `-ggdb`, đọc trực tiếp bằng `build/Pixhawk_ChibiOS.elf`.

## 5. Về `upload.bat` đứng ở `Erase 0%`
- Xóa toàn bộ 2 MB flash của STM32F427 mất khoảng 15–30 s. Bộ nạp chỉ báo phần trăm khi bootloader trả lời.
- QGC nạp thành công, nên đường nạp không phải nguyên nhân. Tiếp tục dùng QGC cho các bước trên là được.
