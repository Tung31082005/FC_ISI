# Nhánh `dev/thinh`: Thay đổi, Biên dịch & Kiểm thử thực tế

- **Nền:** `base_dev` @ `f238eb4`
- **Commit chính:** `b33c4a1`
- **Tài liệu kỹ thuật chi tiết:** [MAVLINK_PARAM_PERSISTENCE_AND_LINK.md](MAVLINK_PARAM_PERSISTENCE_AND_LINK.md)

> ⚠️ **Trạng thái:**
> - Đã kiểm thử bằng build, mô phỏng Host-SIL và unit test.
> - **Chưa bay thử trên phần cứng thật.**
> - Code ESP32 **chưa build bằng PlatformIO thật**: môi trường phát triển không tải được toolchain ESP32, chỉ biên dịch thử trên máy thường với thư viện Arduino giả lập.
>
> Làm theo mục 4 trước khi bay.

---

## 1. Những gì đã sửa

### 1.1. `PARAM_SET` qua MAVLink không được lưu (mất khi khởi động lại)

| | Trước | Sau |
|---|---|---|
| `PARAM_SET` | Chỉ ghi RAM | RAM ngay, sau đó **tự lưu FRAM sau 500 ms** (gộp nhiều lệnh liên tiếp thành 1 lần ghi) |
| Áp hiệu lực | `flight_controller_sync_params()` gọi từ luồng MAVLink (tranh chấp luồng) | Luồng main gọi `cli_apply_param()`, **chung hàm với CLI**, áp đúng cả PID, calib, trim, ALT_HOLD |
| Tham số calib (`CAL_*`) đổi qua WiFi | Không nạp vào driver | Nạp vào driver |
| `MAV_CMD_PREFLIGHT_STORAGE` | `UNSUPPORTED` | `0` = đọc lại FRAM, `1` = ghi FRAM, `2` = mặc định. Lệnh `0` và `2` bị **DENIED khi ARMED**. FRAM lỗi thì trả về `FAILED` |
| Gói bị cắt cụt khi hàng đợi UART đầy | Có thể xảy ra | Bỏ nguyên gói, đếm vào `tx_dropped` |

**File sửa:**
- `firmware/src/comms/mavlink/mavlink_service.c/.h`
- `firmware/src/drivers/param_mgr.c/.h` (thêm `param_reload()`)
- `firmware/src/main.c`

### 1.2. Baudrate TELEM1 ↔ ESP32 không đồng nhất

| | Trước | Sau |
|---|---|---|
| Firmware | 921600 (hằng số cứng) | `TELEM1_LINK_BAUD` = **921600** (một nguồn duy nhất) |
| `esp32_mavlink_wifi` | 921600 (NVS) | **AUTO**: bắt đầu ở 921600, chỉ khóa tốc độ khi nhận gói MAVLink **đúng CRC** |
| `esp32_diag` | 57600, **không bao giờ khớp** | `TELEM1_LINK_BAUD` (921600) |

- Nguồn duy nhất của tốc độ là **`shared/telem1_link.h`**.
- Firmware đọc file này qua `firmware/Makefile` (`UINCDIR = ../shared`).
- Hai project ESP32 đọc qua `platformio.ini` (`-I${PROJECT_DIR}/../shared`).
- Tốc độ chuẩn **921600**, ESP32 dùng bộ đệm 4 KB. Điều kiện an toàn và phương án lùi về 115200: xem tài liệu kỹ thuật, mục 2.3.
- Giữ dây TELEM1 ↔ ESP32 **ngắn (dưới 20 cm)**.

### 1.3. ALT_HOLD không giữ độ cao, drone trôi
Port phần điều khiển bay từ nhánh `fix/althold-telemetry`:
- **Nguyên nhân:** phần bù sai số bị kẹp 0.30 m/s², chỉ bù được khoảng 1.4% ga, trong khi ga hover cố định 0.45.
- **Sửa:**
  - Giới hạn bù nâng lên 6 m/s², dùng gain kiểu PX4 (`MPC_Z_P`, `MPC_Z_VEL_P`, `MPC_Z_VEL_I`, `MPC_Z_VEL_D`).
  - **Tự học ga hover** `MPC_THR_HOVER`, lưu vào FRAM khi disarm.
  - STABILIZE: cần ga ở giữa (50%) tương ứng ga hover (`MPC_THR_CURVE`).
  - Trim cân bằng `SENS_BOARD_X_OFF` / `SENS_BOARD_Y_OFF` cùng lệnh CLI **`cal_level`**.
  - dt vòng ngoài được đo thực tế.
  - Bảng tham số FRAM cũ được **nâng cấp mà vẫn giữ PID và calib**.
- **File sửa:**
  - `firmware/src/control/altitude/alt_control.c/.h`
  - `firmware/src/control/flight_controller.c`
  - `firmware/src/comms/cli.c/.h`
  - `firmware/src/estimation/altitude/altitude_kf.c`

### 1.4. App Rust: tab `TUN` (Phân tích đáp ứng & chỉnh PID)
- **3 đồ thị thời gian thực:**
  - Roll / Pitch / Yaw: setpoint (nét đứt) so với đáp ứng (nét liền).
  - Tốc độ góc p / q / r: setpoint so với thực tế.
  - Motor M1–M4 cùng ga setpoint.
- **Thanh chỉnh PID** theo trục Roll / Pitch / Yaw / Độ cao: thanh trượt, nút ±10%, Send, Save FRAM, Reload, Revert. Kèm sai số bám RMS của từng trục.
- **Nguồn dữ liệu:**
  - USB: trường `CTL:[...]` trong dòng telemetry 50 Hz.
  - WiFi: gói MAVLink mới `ATTITUDE_TARGET` (#83, 25 Hz) và `SERVO_OUTPUT_RAW` (#36, 10 Hz).
- **File sửa:** `gcs/src/ui/tuning_view.rs` (mới), `app.rs`, `state.rs`, `telemetry/parser.rs`, `telemetry/mavlink_v2.rs`, `param.rs`, `Cargo.toml` (thêm `egui_plot`).

### 1.5. Tham số mới
Các tham số được thêm vào **cuối bảng**, ID cũ giữ nguyên:

| ID | Tên | Mặc định | Ý nghĩa |
|---|---|---|---|
| 44 | `MPC_THR_HOVER` | 0.45 | Ga hover (tự học) |
| 45 | `MPC_HOVER_LRN` | 1 | Bật học ga hover |
| 46 | `MPC_THR_CURVE` | 0 | 0 = stick 50% là ga hover, 1 = tuyến tính |
| 47 | `MPC_Z_P` | 1.0 | Sai số độ cao → tốc độ leo |
| 48 | `MPC_Z_VEL_P` | 4.0 | P tốc độ leo |
| 49 | `MPC_Z_VEL_I` | 2.0 | I tốc độ leo |
| 50 | `MPC_Z_VEL_D` | 0.0 | D tốc độ leo |
| 51 | `SENS_BOARD_X_OFF` | 0 | Trim roll (°), đặt bằng `cal_level` |
| 52 | `SENS_BOARD_Y_OFF` | 0 | Trim pitch (°), đặt bằng `cal_level` |

---

## 2. Biên dịch & nạp

### 2.1. Pixhawk 2.4.8 (firmware ChibiOS)

```bat
build.bat
upload.bat
```

- `build.bat` chạy `make` trong `firmware/`, rồi đóng gói thành `firmware/build/Pixhawk_ChibiOS.px4`.
- Bản build sạch tham khảo: **170,760 byte Flash**.
- `upload.bat`: cắm USB khi được nhắc, firmware được nạp vào `0x08004000`.
- **Lần đầu** sau khi nạp: bảng FRAM tự nâng cấp (giữ PID/calib cũ, thêm 9 tham số mới). Kiểm tra bằng lệnh `param_list`.

### 2.2. ESP32: WiFi bridge (dùng khi bay)

```bat
upload_esp32_wifi.bat
```

- Cần Python và PlatformIO (`python -m pip install platformio`).
- **Phải build từ trong repo:** project dùng `../shared/telem1_link.h`, copy riêng thư mục ra ngoài sẽ không build được.
- WiFi AP `Pixhawk_MAVLink` / mật khẩu `pixhawk1234`. Web cấu hình ở `http://192.168.4.1`.
- Sau khi nạp: vào web, mục "TELEM1 Baudrate", chọn **AUTO** rồi bấm Save và Reboot. NVS dùng khóa mới `baud2`, nên mặc định đã là AUTO.

### 2.3. ESP32: Diagnostic (chỉ để kiểm tra dây, không có WiFi)

```bat
upload_esp32_diag.bat
```

Nạp xong sẽ tự mở Serial Monitor 115200 trên USB của ESP32.

### 2.4. Đấu dây Pixhawk TELEM1 ↔ ESP32

| Pixhawk TELEM1 | ESP32 |
|---|---|
| pin 2 TX | GPIO15 (RX2) |
| pin 3 RX | GPIO13 (TX2) |
| pin 6 GND | GND (**bắt buộc nối chung**) |

Không nối pin 5V của TELEM1 nếu ESP32 đã được cấp nguồn qua USB.

### 2.5. App Rust (Aero-Rust GCS)

```bat
run_gcs.bat
```

Hoặc chạy trực tiếp `cd gcs && cargo run --release`. Lần build đầu sẽ tải thêm crate `egui_plot`.

---

## 3. Kiểm thử phần mềm (không cần phần cứng)

| Bộ test | Lệnh | Kết quả trên nhánh |
|---|---|---|
| Firmware ARM | `build.bat` | Build sạch OK |
| Host-SIL (C thật của firmware) | Xem `tests/host_sil` | **11/11 PASS** |
| App Rust | `cd gcs && cargo test` | **25/25 PASS** |
| Định dạng gói MAVLink | `python tools/test_mavlink_v2.py` | 4/4 PASS |

Các test mới trong Host-SIL:
- **Test 9 – ALT_HOLD với drone cần 62% ga để hover:**
  - Code cũ rơi từ 2.1 m xuống đất.
  - Code mới giữ quanh 2.06 m, lệch tối đa 0.31 m, ga hover học được 0.585 (lý thuyết 0.587).
- **Test 10 – Nâng cấp bảng FRAM cũ:** giá trị cũ được giữ nguyên.
- **Test 11 – PARAM_SET và `PREFLIGHT_STORAGE`:**
  - Giá trị còn sau khi khởi động lại.
  - 20 lệnh liên tiếp chỉ tốn tối đa 2 lần ghi FRAM.
  - Giá trị vượt giới hạn bị kẹp.
  - Lệnh 0 / 1 / 2 đúng; `DENIED` khi ARMED; `FAILED` khi FRAM lỗi.

---

## 4. Kiểm thử thực tế trên phần cứng

**THÁO CÁNH QUẠT** cho các bước 4.1 đến 4.5. Chỉ lắp cánh từ bước 4.6.

### 4.1. Firmware & tham số (USB)
1. Nạp firmware, mở GCS, kết nối USB (port AUTO).
2. Tab **CLI**, gõ `param_list`. Phải thấy 53 tham số, gồm các ID 44–52, và giá trị PID cũ **không bị reset**.
3. Gõ `telem_info`. TELEM1 phải là **921600**.

### 4.2. Link TELEM1 ↔ ESP32
1. Nạp `esp32_diag`, đấu dây theo mục 2.4, mở Serial Monitor.
   - **Đạt:** mỗi giây có dòng `[TELEM1] OK:…/s CRC_ERR:0 … HB:1 ATT:50 …` với `OK` khoảng 100 và `CRC_ERR` xấp xỉ 0.
   - Không có byte nào: đấu dây sai (TX/RX phải chéo nhau) hoặc thiếu GND.
   - Có byte nhưng toàn lỗi CRC: sai baud; kiểm tra firmware có đúng bản mới không.
2. Nạp `esp32_mavlink_wifi`, nối máy tính vào WiFi `Pixhawk_MAVLink`, mở `http://192.168.4.1`.
   - **Đạt:** "TELEM1 Baud: 921600 (auto, khóa)", MAVLink RX khoảng 100+ pkt/s, CRC Errors gần như đứng yên.
   - Thử đổi tốc độ firmware bằng `telem_baud 1 115200` (CLI USB). Trong vòng khoảng 10 s web phải tự chuyển sang 115200 và khóa. Đổi lại bằng `telem_baud 1 921600`.

### 4.3. PARAM_SET qua WiFi được lưu thật
1. GCS chọn port **WIFI UDP (:14550)** và bấm CONNECT.
2. Tab **TUN**, trục Roll: đổi `MC_RR_P` từ 0.15 lên 0.16 (bấm `+`). Nhãn `FC:` phải chuyển sang 0.1650 sau khoảng 1 s.
3. Chờ 2 s rồi **rút pin hoặc USB, cắm lại**, kết nối lại và gõ `param_get MC_RR_P` (CLI USB).
   - **Đạt:** giá trị là **0.165**. Code cũ sẽ ra 0.15.
4. Bấm **Save FRAM** trong tab TUN. Tab CLI phải hiện `[MAV_ACK] cmd=245 result=0` (ACCEPTED).
5. Đặt `MC_RR_P` về giá trị gốc.

### 4.4. Đồ thị TUN
1. Disarmed, cầm drone nghiêng tay. Đồ thị **Angle** và **Body rate** phải chạy theo, có khoảng 50 mẫu/s.
2. Arm (có thể không lắp cánh), gạt stick roll. Đường setpoint nét đứt phải đổi theo stick; motor M1–M4 thay đổi ngược chiều nhau giữa trái và phải.
3. Thử cả USB và WIFI UDP; cả hai phải ra đồ thị.

### 4.5. Trim cân bằng
1. Đặt drone trên mặt phẳng (kiểm tra bằng thước thủy), disarmed, để yên.
2. Gõ `cal_level`. Phải hiện `[CAL_LEVEL] OK trim R:… P:… deg (Saved to FRAM)`.
   - Trim lớn hơn khoảng 5° thường là FC lắp lệch hoặc chưa calib gia tốc: calib accel 6 mặt (tab CAL) trước rồi chạy lại.

### 4.6. Bay thử: lắp cánh, sân rộng, không người xung quanh
1. **STABILIZE** (công tắc mode vị trí 1):
   - Cất cánh thấp khoảng 1 m.
   - Cần ga ở khoảng giữa phải gần lơ lửng (sau vài lần bay ga hover tự học sẽ chuẩn hơn).
   - Thả stick roll/pitch: drone không được trượt mạnh về một phía (nhờ trim).
2. Lơ lửng ổn định khoảng 10 s rồi chuyển **ALT_HOLD** (vị trí 2), **để cần ga ở giữa**:
   - **Đạt:** độ cao giữ trong khoảng ±0.5 m. Đẩy ga lên thì leo, kéo xuống thì hạ, thả về giữa thì giữ.
   - Nếu tụt hoặc vọt mạnh: chuyển ngay về STABILIZE và báo nhóm kèm log blackbox.
3. Hạ cánh rồi disarm. Gõ `param_get MPC_THR_HOVER`: phải khác 0.45 (đã học và lưu).
4. Chỉnh PID khi bay (tab TUN): **mỗi lần chỉ đổi 1 gain, tối đa khoảng 20%**, nhìn đồ thị rồi mới chỉnh tiếp.

### 4.7. Ghi nhận kết quả
Với mỗi bước trên, ghi ĐẠT/KHÔNG ĐẠT, kèm ảnh chụp tab TUN hoặc web ESP32, và file log SD (`log_list`, `tools/download_log.py`) nếu có lỗi. Đưa kết quả vào phần comment của Pull Request.

---

## 5. Giới hạn đã biết
- Chưa có GPS position hold (Loiter), nên drone vẫn có thể trôi nhẹ theo gió.
- Lệnh ARM qua MAVLink vẫn được phép (giữ quyết định của `base_dev`, có pre-arm check).
- PARAM_SET qua **CLI USB** vẫn chỉ đổi RAM, cần `param_save` (giữ hành vi cũ). Qua **MAVLink** thì tự lưu.
- Font của app Rust không có dấu tiếng Việt, nên chữ trong tab TUN là tiếng Anh, đồng bộ với cả app.
