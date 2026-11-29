# MAVLink: Lưu tham số vào FRAM & Đồng bộ tốc độ TELEM1 ↔ ESP32

Nhánh `dev/thinh` (tách từ `base_dev` @ `f238eb4`).

---

## 1. Lỗi: `PARAM_SET` chỉ đổi trong RAM, mất khi khởi động lại

### 1.1. Nguyên nhân (code cũ trong `comms/mavlink/mavlink_service.c`)

```
GCS/ESP32 --PARAM_SET--> handle_param_set()
                           ├─ param_set(id, v)              -> chỉ ghi vào param_table[] trong RAM
                           ├─ flight_controller_sync_params() -> gọi từ LUỒNG MAVLINK (tranh chấp luồng main)
                           └─ gửi PARAM_VALUE
                         (không có param_save_all() -> FRAM giữ giá trị cũ)

COMMAND_LONG(MAV_CMD_PREFLIGHT_STORAGE=245) -> rơi vào nhánh "UNSUPPORTED"
```

Hệ quả:
- Chỉnh PID qua WiFi bay được ngay, nhưng **rút pin là mất**. FRAM vẫn giữ giá trị cũ.
- Bấm "Save" trên QGC hoặc trên GCS (gửi `PREFLIGHT_STORAGE`) nhận về `UNSUPPORTED`.
- `flight_controller_sync_params()` chạy trong luồng MAVLink, trong khi luồng main cũng đang dùng bộ điều khiển ngoài, nên có thể xảy ra tranh chấp dữ liệu.
- Tham số hiệu chuẩn (`CAL_ACC*`, `CAL_GYRO*`, `CAL_MAG*`) đổi qua MAVLink **không được nạp vào driver**, vì chỉ có lệnh CLI `param_set` mới làm việc đó.

### 1.2. Cách sửa: tách 3 việc của một lần PARAM_SET

| Bước | Ở đâu | Làm gì | Vì sao |
|---|---|---|---|
| 1. RAM | Luồng MAVLink (`handle_param_set`) | `param_set()` kẹp giá trị vào `[min, max]`, rồi trả về `PARAM_VALUE` chứa **giá trị thực đã lưu** | Đúng giao thức MAVLink param: GCS thấy ngay nếu giá trị bị kẹp |
| 2. Có hiệu lực | **Luồng main** (`main.c`) | Bật bit `param_changed_mask`; luồng main lấy ra bằng `mavlink_service_take_param_changes()` rồi gọi `cli_apply_param(id)` | Chỉ một luồng được đụng vào trạng thái của bộ điều khiển bay. Dùng **chung một hàm** với lệnh CLI `param_set` (PID, calib, trim, ALT_HOLD) |
| 3. Lưu FRAM | Luồng MAVLink (`service_param_save`) | Hẹn ghi `param_save_all()` sau **500 ms**; mỗi PARAM_SET mới sẽ dời hẹn lại | Kéo thanh trượt PID sinh 20 PARAM_SET/giây nhưng chỉ tốn **1 lần ghi FRAM** |

Ghi FRAM thất bại (chip lỗi hoặc bus bận) thì tự thử lại sau 1 s. Bộ đếm `param_save_ok`, `param_save_fail` và `param_save_pending` có trong `mavlink_service_get_stats()`.

Một lần ghi FRAM chỉ khoảng 224 byte ở 10.5 MHz (chưa tới 0.3 ms) và giữ khóa bus SPI2 (`spiAcquireBus`). Vì vậy ghi khi đang bay vẫn an toàn, giống cách PX4 tự lưu tham số.

### 1.3. `MAV_CMD_PREFLIGHT_STORAGE` (245)

| `param1` | Hành động | Khi ARMED | ACK |
|---|---|---|---|
| `0` | Đọc lại toàn bộ từ FRAM (`param_reload()`), bỏ thay đổi chưa lưu | **DENIED** | `ACCEPTED` hoặc `FAILED` |
| `1` | Ghi toàn bộ xuống FRAM ngay lập tức | Cho phép | `ACCEPTED` hoặc `FAILED` |
| `2` | Về mặc định nhà máy và ghi xuống FRAM | **DENIED** | `ACCEPTED` hoặc `FAILED` |

Sau lệnh 0 hoặc 2:
- Mọi tham số được áp lại qua `cli_apply_param`.
- Danh sách tham số được gửi lại cho GCS để giao diện đồng bộ.

`DENIED` khi ARMED là để không có bước nhảy gain giữa lúc đang bay.

`param_reload()` được tách ra từ bộ nạp lúc khởi động (`load_param_table()` trong `param_mgr.c`). Bộ nạp này đọc được cả bảng cũ có ít tham số hơn: giữ nguyên giá trị cũ và điền mặc định cho tham số mới.

### 1.4. Kiểm chứng (Host-SIL, `tests/host_sil`, test 11)

Test chạy **code C thật** của `mavlink_service.c`, `mavlink_v2.c` và `param_mgr.c` với FRAM giả lập:

1. PARAM_SET: giá trị đổi trong RAM, bit "áp ngay" được bật, FRAM được ghi sau thời gian chờ.
2. Mô phỏng khởi động lại bằng `param_mgr_init()`: **giá trị vẫn còn**.
3. 20 PARAM_SET liên tiếp: chỉ tối đa 2 lần ghi FRAM, giữ giá trị cuối cùng.
4. Giá trị vượt giới hạn bị kẹp, và giá trị đã kẹp là giá trị được lưu.
5. Lệnh 0 / 1 / 2 cho đúng kết quả; lệnh 2 khi ARMED trả về `DENIED`; FRAM hỏng thì trả về `FAILED`.

---

## 2. Lỗi: baudrate TELEM1 không đồng nhất

### 2.1. Trước khi sửa

| Thành phần | Baud | Nguồn |
|---|---|---|
| Firmware TELEM1 (`telemetry.h`) | 921600 | hằng số cứng |
| `esp32_mavlink_wifi` | 921600 | NVS (người dùng có thể đổi trên web) |
| `esp32_diag` | **57600** | hằng số cứng → **không bao giờ khớp**, chỉ thấy lỗi CRC |
| Comment trong `main.c` | "57600" | sai |

### 2.2. Sau khi sửa: một nguồn duy nhất

`shared/telem1_link.h`:

```c
#define TELEM1_LINK_BAUD  921600UL
```

Các nơi dùng hằng số này:
- Firmware: `telemetry.h`, với `firmware/Makefile` có `UINCDIR = ../shared`.
- `esp32_mavlink_wifi` và `esp32_diag`: trong `platformio.ini` thêm `build_flags = -I${PROJECT_DIR}/../shared`.

Muốn đổi tốc độ thì **chỉ sửa một chỗ**, rồi build lại cả firmware lẫn ESP32.

### 2.3. Tốc độ chuẩn 921600 và điều kiện để chạy an toàn

Nhóm chọn **921600**, cũng là tốc độ chuẩn cho bridge WiFi của ArduPilot/PX4.

- **Băng thông:** dịch vụ MAVLink cần khoảng 5 kB/s, cộng thêm 3.7 kB/s lúc gửi danh sách tham số. Tổng **dưới 10%** của 92 kB/s, dư rất nhiều.
- **Sai số clock của STM32** (USART2, APB1 = 42 MHz): 921600 → USARTDIV 2.875 → 913043 bps, lệch **−0.93%**. Vẫn dưới ngưỡng 2% mà UART chịu được. ESP32 tạo 921600 gần như chính xác.
- **Hàng đợi phần cứng của ESP32** chỉ 128 byte, ở 921600 đầy sau khoảng 1.4 ms. Vì vậy cả hai chương trình ESP32 dùng **bộ đệm vòng 4 KB** (`Serial2.setRxBufferSize(4096)`, khoảng 44 ms dữ liệu): ngắt WiFi hoặc web có trễ cũng không mất byte.
- **Dây nối:** giữ dây TELEM1 ↔ ESP32 **ngắn (dưới 20 cm)**, xoắn chung với GND.
- **Nếu lỗi CRC tăng đều** (dây dài, nhiễu motor): đổi `TELEM1_LINK_BAUD` thành `115200UL` trong `shared/telem1_link.h` rồi build lại cả firmware lẫn ESP32. 115200 vẫn đủ băng thông, dùng khoảng 75%.

### 2.4. Lưới an toàn: auto-baud dựa trên CRC (ESP32 WiFi bridge)

- Mặc định web để **AUTO** (khóa NVS mới là `baud2`, giá trị 0 nghĩa là AUTO; giá trị 921600 cũ trong NVS bị bỏ qua).
- ESP32 bắt đầu ở `TELEM1_LINK_BAUD`.
- Nếu sau 2.5 s chưa có **gói MAVLink nào đúng CRC**, ESP32 thử lần lượt `{921600, 115200, 57600, 230400}`.
- Có gói đúng CRC thì **khóa** tốc độ đó. Nếu mất link quá 5 s (ví dụ FC vừa nạp firmware khác tốc độ) thì dò lại từ đầu.
- Khóa dựa trên **CRC hợp lệ**, không dựa trên "có byte đến". Sai baud vẫn sinh ra byte, nhưng gần như không thể ra đúng CRC X.25.
- Web hiển thị "TELEM1 Baud: 921600 (auto, khóa)".
- Đã test giả lập: FC ở 921600 khóa ngay; FC ở 115200 hoặc 57600 (ví dụ firmware cũ hoặc đã đổi bằng `telem_baud`) khóa sau khoảng 2.5–5 s.

### 2.5. Chống gói bị cắt cụt

`send_pkt()` chỉ gửi khi hàng đợi TX của `SD2` còn đủ chỗ cho **cả gói**. Nếu không đủ, gói bị bỏ nguyên vẹn và đếm vào `tx_dropped`.

Trước đây `chnWriteTimeout` có thể gửi đi nửa gói, làm bên nhận mất đồng bộ và hỏng luôn các gói sau.

---

## 3. Gói MAVLink mới cho tab TUN của GCS

| Gói | Tần số | Nội dung |
|---|---|---|
| `ATTITUDE_TARGET` (#83) | 25 Hz | quaternion setpoint (roll/pitch/yaw), setpoint tốc độ góc p/q/r, ga |
| `SERVO_OUTPUT_RAW` (#36) | 10 Hz | motor M1..M4 (µs) |

Qua USB, cùng dữ liệu nằm trong trường `CTL:[...]` của dòng telemetry ASCII 50 Hz.

## 4. Đấu dây (không đổi)

| Pixhawk TELEM1 | ESP32 |
|---|---|
| pin 2 TX | GPIO15 (RX2) |
| pin 3 RX | GPIO13 (TX2) |
| pin 6 GND | GND |
