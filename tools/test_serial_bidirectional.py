#!/usr/bin/env python3
"""
================================================================================
  KIỂM TRA GIAO TIẾP 2 CHIỀU PC <---> PIXHAWK STM32F427 (MAVLINK 2.0 & SERIAL)
================================================================================
Công cụ kiểm tra kết nối và truyền nhận dữ liệu 2 chiều chuẩn PX4 FMUv2:
1. Tự động quét và phát hiện cổng COM của Pixhawk (VID: 0x26AC, PID: 0x0011).
2. Lắng nghe và giải mã tự động các gói tin MAVLink 2.0 (HEARTBEAT, ATTITUDE, SYS_STATUS, VFR_HUD).
3. Hỗ trợ gửi lệnh điều khiển xuống STM32:
   - 'arm': Gửi lệnh mở khóa động cơ (MAV_CMD_COMPONENT_ARM_DISARM param1=1)
   - 'disarm': Gửi lệnh khóa động cơ (param1=0)
   - 'param': Gửi lệnh yêu cầu danh sách tham số (PARAM_REQUEST_LIST)
   - Chuỗi văn bản tùy ý: Gửi raw byte xuống STM32.
"""

import sys
import time
import threading

try:
    import serial
    import serial.tools.list_ports
except ImportError:
    print("[LỖI] Cần cài đặt pyserial: pip install pyserial")
    sys.exit(1)

try:
    from pymavlink.dialects.v20 import common as mavlink2
    HAVE_PYMAVLINK = True
except ImportError:
    HAVE_PYMAVLINK = False

def find_pixhawk_port():
    ports = list(serial.tools.list_ports.comports())
    pixhawk_ports = []
    for p in ports:
        desc = (p.description or "").lower()
        if "px4" in desc or "pixhawk" in desc or "stm" in desc or "chibios" in desc:
            pixhawk_ports.append(p.device)
        elif p.vid == 0x26AC or (p.vid == 0x1209 and p.pid == 0x5741):
            pixhawk_ports.append(p.device)
    
    if pixhawk_ports:
        return pixhawk_ports[0]
    return "COM9" if any(p.device == "COM9" for p in ports) else ("COM5" if any(p.device == "COM5" for p in ports) else (ports[0].device if ports else None))

def reader_thread(ser, stop_event):
    """Luồng đọc và giải mã MAVLink 2.0 từ STM32 gửi lên máy tính"""
    print("\n[BẮT ĐẦU LẮNG NGHE DỮ LIỆU TỪ PIXHAWK]...")
    
    mav = mavlink2.MAVLink(None) if HAVE_PYMAVLINK else None
    last_print = 0

    while not stop_event.is_set():
        try:
            if ser.in_waiting > 0:
                raw_bytes = ser.read(ser.in_waiting)
                if not raw_bytes:
                    continue

                # Hiển thị trực tiếp nếu là chuỗi văn bản ASCII từ RTOS (Log / Telemetry)
                is_text = False
                try:
                    text_str = raw_bytes.decode('utf-8')
                    if any(c in text_str for c in "\r\n[]:"):
                        print(text_str, end="", flush=True)
                        is_text = True
                except Exception:
                    pass

                if not is_text and HAVE_PYMAVLINK:
                    for b in raw_bytes:
                        try:
                            msg = mav.parse_char(bytes([b]))
                            if msg:
                                msg_type = msg.get_type()
                                now = time.time()
                                
                                if msg_type == "HEARTBEAT":
                                    armed = bool(msg.base_mode & 128)
                                    status_str = "ARMED" if armed else "DISARMED"
                                    print(f"\n[MAVLink HEARTBEAT] Type: {msg.type} | Autopilot: {msg.autopilot} (PX4) | Mode: {status_str} | Status: {msg.system_status}")
                                
                                elif msg_type == "ATTITUDE":
                                    # In góc nghiêng mỗi 200ms để không làm ngập màn hình
                                    if now - last_print >= 0.2:
                                        last_print = now
                                        roll_deg  = msg.roll * (180.0 / 3.14159265)
                                        pitch_deg = msg.pitch * (180.0 / 3.14159265)
                                        yaw_deg   = msg.yaw * (180.0 / 3.14159265)
                                        print(f"\r[MAVLink ATTITUDE] Roll: {roll_deg:+6.1f}° | Pitch: {pitch_deg:+6.1f}° | Yaw: {yaw_deg:+6.1f}°   ", end="", flush=True)
                                
                                elif msg_type == "SYS_STATUS":
                                    volt = msg.voltage_battery / 1000.0
                                    print(f"\n[MAVLink SYS_STATUS] Pin: {volt:.2f}V | Load: {msg.load / 10.0:.1f}% | Sensors Health: {hex(msg.onboard_control_sensors_health)}")

                                elif msg_type == "STATUSTEXT":
                                    text = msg.text.decode('utf-8', errors='ignore') if isinstance(msg.text, bytes) else str(msg.text)
                                    print(f"\n[MAVLink STATUSTEXT] >> {text.strip()} <<")
                                
                                elif msg_type == "COMMAND_ACK":
                                    print(f"\n[MAVLink COMMAND_ACK] Command: {msg.command} -> Result: {msg.result} (0=ACCEPTED)")

                                elif msg_type == "PARAM_VALUE":
                                    param_id = msg.param_id.decode('utf-8', errors='ignore') if isinstance(msg.param_id, bytes) else str(msg.param_id)
                                    print(f"\n[MAVLink PARAM] {param_id.strip()} = {msg.param_value:.2f} ({msg.param_index + 1}/{msg.param_count})")
                        except Exception:
                            pass
                else:
                    # In dạng chuỗi ASCII / Hex nếu chưa cài pymavlink
                    text = "".join([chr(b) if 32 <= b <= 126 or b in (10, 13) else f"\\x{b:02X}" for b in raw_bytes])
                    print(f"\n[RAW DATA] ({len(raw_bytes)} bytes): {text}", end="", flush=True)
            time.sleep(0.005)
        except Exception as e:
            if not stop_event.is_set():
                print(f"\n[Lỗi đọc Serial]: {e}")
            break

def main():
    target_port = sys.argv[1] if len(sys.argv) > 1 else find_pixhawk_port()
    baudrate = int(sys.argv[2]) if len(sys.argv) > 2 else 115200

    print("=" * 75)
    print("  GIAO TIẾP 2 CHIỀU PC <---> PIXHAWK STM32F427 (MAVLINK 2.0 / USB CDC)")
    print("=" * 75)
    
    ports = [f"{p.device} ({p.description}) [VID:{hex(p.vid) if p.vid else 'None'}:PID:{hex(p.pid) if p.pid else 'None'}]" for p in serial.tools.list_ports.comports()]
    print("Các cổng COM đang hiện diện trên PC:")
    for p in ports:
        print(f"  - {p}")

    if not target_port:
        print("\n[CẢNH BÁO] Không tìm thấy cổng COM Pixhawk! Hãy kiểm tra cáp USB.")
        sys.exit(1)

    print(f"\n-> Mục tiêu kết nối: {target_port} @ {baudrate} baud")
    try:
        ser = serial.Serial(target_port, baudrate, timeout=1.0)
        print(f"[THÀNH CÔNG] Đã mở cổng {target_port}!")
    except Exception as e:
        print(f"[THẤT BẠI] Không thể mở {target_port}: {e}")
        print("Mẹo: Đảm bảo QGroundControl đã ngắt kết nối (hoặc tắt) cổng này trước khi chạy script.")
        sys.exit(1)

    stop_event = threading.Event()
    t = threading.Thread(target=reader_thread, args=(ser, stop_event), daemon=True)
    t.start()

    mav = mavlink2.MAVLink(None, srcSystem=255, srcComponent=0) if HAVE_PYMAVLINK else None

    print("\nCác lệnh có sẵn:")
    print("  - Gõ 'arm'    : Mở khóa động cơ (ARM)")
    print("  - Gõ 'disarm' : Khóa động cơ (DISARM)")
    print("  - Gõ 'param'  : Yêu cầu danh sách tham số (PARAM_REQUEST_LIST)")
    print("  - Gõ 'quit'   : Thoát chương trình\n")

    try:
        while True:
            cmd = input().strip().lower()
            if cmd in ("quit", "exit"):
                break
            
            if cmd == "arm" and HAVE_PYMAVLINK:
                # Gửi MAV_CMD_COMPONENT_ARM_DISARM param1=1.0
                msg = mavlink2.MAVLink_command_long_message(
                    target_system=1, target_component=1,
                    command=mavlink2.MAV_CMD_COMPONENT_ARM_DISARM,
                    confirmation=0, param1=1.0, param2=0, param3=0, param4=0, param5=0, param6=0, param7=0
                )
                ser.write(msg.pack(mav))
                print("[PC -> STM32] Đã gửi lệnh: ARM MOTORS (MAV_CMD_COMPONENT_ARM_DISARM param1=1.0)")
            
            elif cmd == "disarm" and HAVE_PYMAVLINK:
                # Gửi MAV_CMD_COMPONENT_ARM_DISARM param1=0.0
                msg = mavlink2.MAVLink_command_long_message(
                    target_system=1, target_component=1,
                    command=mavlink2.MAV_CMD_COMPONENT_ARM_DISARM,
                    confirmation=0, param1=0.0, param2=0, param3=0, param4=0, param5=0, param6=0, param7=0
                )
                ser.write(msg.pack(mav))
                print("[PC -> STM32] Đã gửi lệnh: DISARM MOTORS (MAV_CMD_COMPONENT_ARM_DISARM param1=0.0)")

            elif cmd == "param" and HAVE_PYMAVLINK:
                msg = mavlink2.MAVLink_param_request_list_message(target_system=1, target_component=1)
                ser.write(msg.pack(mav))
                print("[PC -> STM32] Đã gửi yêu cầu: PARAM_REQUEST_LIST")
            
            elif cmd:
                payload = (cmd + "\r\n").encode('utf-8')
                ser.write(payload)
                print(f"[PC -> STM32] Đã gửi raw text ({len(payload)} bytes): {repr(cmd)}")

    except (KeyboardInterrupt, EOFError):
        pass
    finally:
        stop_event.set()
        ser.close()
        print("\n[ĐÃ ĐÓNG KẾT NỐI]")

if __name__ == "__main__":
    main()
