# Báo Cáo Sự Cố: Pixhawk 2.4.8 Không Boot Được Firmware `FC_ISI` (Kẹt Vòng Lặp Bootloader)

## 1. Môi Trường & Phần Cứng
- **Bo mạch:** Pixhawk 2.4.8 (STM32F427VIT6, `Flash: 2080768 bytes`, `Chip: 0x20016419`, `Family: STM32F42x`, `Revision: 3`).
- **Bootloader:** PX4 Bootloader v5 (`Board ID: 9`, USB ID `26ac:0011`, nạp ứng dụng từ `0x08004000`).
- **Máy build (Windows):** GNU Arm Toolchain **14.2.Rel1** (`winget install Arm.GnuArmEmbeddedToolchain`), `make 4.4.1` (`ezwinports.make`). *(Lưu ý: `AGENTS.md` gốc dùng GCC 9.3.1 `9-2020-q2-update`)*.
- **Nhánh đã thử:** `feat/vio` (`1c34b39`) và `base_dev` (`f238eb4`).

---

## 2. Hiện Tượng Lỗi
1. Khi nạp bằng `.\upload.bat` (`tools/px4_uploader.py`), quá trình thường đứng ở `Erase 0%` trên `COM7`.
2. Khi nạp bằng **QGroundControl** (Custom firmware file `firmware\build\Pixhawk_ChibiOS.px4`), QGC báo thành công hoàn toàn:
   - `Erase complete` → `Program complete` → `Verify complete` → `Rebooting board` → `Upgrade complete`.
3. **Sau khi nạp xong:**
   - Đèn **FMU B/E (`PE12`)** trên Pixhawk **nháy nhanh loạn** (nhịp PX4 Bootloader), **không** nháy `1 Hz`.
   - Cắm sang Jetson kiểm tra `dmesg` thấy thiết bị **reboot vòng lặp mỗi ~4.6 giây** ở `26ac:0011` (`PX4 BL FMU v2.x`), không bao giờ chuyển sang `0483:5740` (`STMicroelectronics Virtual COM Port`).

---

## 3. Các Điểm Đã Kiểm Tra & Loại Trừ
- **Phần cứng & Bootloader Pixhawk bình thường:** Nạp firmware **PX4 / ArduPilot bản chuẩn** qua QGroundControl thì bo mạch boot và chạy bình thường.
- **Không phải lỗi riêng của nhánh `feat/vio`:** Đã kiểm tra `git diff origin/base_dev..feat/vio -- firmware/ld/ firmware/Makefile firmware/cfg/ firmware/board/` (không có khác biệt), và nạp thử nhánh `base_dev` vẫn bị hiện tượng y hệt.
- **Đã thử tắt `USE_LTO = no`** trong `firmware/Makefile` — vẫn không boot được.
- **`board_id`:** Đã xác nhận `tools/make_px4.py` dùng `board_id = 9` khớp `Found board 9,0 protocol v5 on COM7`.

---

## 4. Hướng Điều Tra Đề Xuất Cho Nhóm Hỗ Trợ
1. **Kiểm tra ảnh hưởng của GCC 14.2.Rel1 vs GCC 9.3.1** khi biên dịch ChibiOS 21.11.x (thử `make clean` và build lại bằng **GCC 9.3.1** đúng chuẩn `AGENTS.md`, hoặc kiểm tra bảng vector ở `0x08004000` trong `Pixhawk_ChibiOS.bin`).
2. **Debug trực tiếp qua ST-Link V2 (SWD)** để xem MCU bị HardFault / reset tại hàm nào ngay sau khi Bootloader nhảy vào `0x08004000` (`__early_init`, `stm32_clock_init`, hay `main()`).
