"""
Xbox / Gamepad -> Aero-Rust GCS RC Bridge (Mode 2, Zero-dependency on Windows)
Reads Xbox 360 / One / Series controller via Windows XInput (slots 0..3)
with automatic fallback to WinMM joyGetPosEx (slots 0..15),
and streams 16-channel RC PWM (1000-2000 us) over UDP 127.0.0.1:14555.

Mapping (Mode 2):
  Left Stick X  -> CH4 (Yaw)
  Left Stick Y  -> CH3 (Throttle: push up = 2000, center = 1500, pull down = 1000)
  Right Stick X -> CH1 (Roll)
  Right Stick Y -> CH2 (Pitch)
  Button A      -> Toggle CH5 (SA: ARM / DISARM)
  Button B      -> Cycle  CH6 (SB: FLIGHT MODE 1000 / 1500 / 2000)
  Button X      -> Cycle  CH7 (SC: 3-Pos 1000 / 1500 / 2000)
  Button Y      -> Toggle CH8 (SD: 2-Pos 1000 / 2000)
  Button LB     -> Hold   CH9 (SE: Momentary 2000 while held)
  Triggers LT/RT-> CH10 (S1 Rotary: 1500 + (RT - LT) * 500)
"""

import ctypes
import socket
import sys
import time


class XInputGamepad(ctypes.Structure):
    _fields_ = [
        ("wButtons", ctypes.c_ushort),
        ("bLeftTrigger", ctypes.c_ubyte),
        ("bRightTrigger", ctypes.c_ubyte),
        ("sThumbLX", ctypes.c_short),
        ("sThumbLY", ctypes.c_short),
        ("sThumbRX", ctypes.c_short),
        ("sThumbRY", ctypes.c_short),
    ]


class XInputState(ctypes.Structure):
    _fields_ = [
        ("dwPacketNumber", ctypes.c_uint32),
        ("Gamepad", XInputGamepad),
    ]


class JoyInfoEx(ctypes.Structure):
    _fields_ = [
        ("dwSize", ctypes.c_uint32),
        ("dwFlags", ctypes.c_uint32),
        ("dwXpos", ctypes.c_uint32),
        ("dwYpos", ctypes.c_uint32),
        ("dwZpos", ctypes.c_uint32),
        ("dwRpos", ctypes.c_uint32),
        ("dwUpos", ctypes.c_uint32),
        ("dwVpos", ctypes.c_uint32),
        ("dwButtons", ctypes.c_uint32),
        ("dwButtonNumber", ctypes.c_uint32),
        ("dwPOV", ctypes.c_uint32),
        ("dwReserved1", ctypes.c_uint32),
        ("dwReserved2", ctypes.c_uint32),
    ]


# XInput button bitmasks
BTN_A = 0x1000
BTN_B = 0x2000
BTN_X = 0x4000
BTN_Y = 0x8000
BTN_LB = 0x0100


def load_xinput():
    for dll_name in ("xinput1_4.dll", "xinput1_3.dll", "xinput9_1_0.dll"):
        try:
            lib = ctypes.windll.LoadLibrary(dll_name)
            lib.XInputGetState.argtypes = [ctypes.c_uint32, ctypes.POINTER(XInputState)]
            lib.XInputGetState.restype = ctypes.c_uint32
            return lib, dll_name
        except OSError:
            continue
    return None, None


def load_winmm():
    try:
        winmm = ctypes.windll.winmm
        winmm.joyGetPosEx.argtypes = [ctypes.c_uint32, ctypes.POINTER(JoyInfoEx)]
        winmm.joyGetPosEx.restype = ctypes.c_uint32
        return winmm
    except Exception:
        return None


def norm_axis(val: int, deadzone: int = 3200) -> float:
    if abs(val) < deadzone:
        return 0.0
    if val > 0:
        return min(1.0, (val - deadzone) / (32767.0 - deadzone))
    return max(-1.0, (val + deadzone) / (32768.0 - deadzone))


def norm_u16_axis(val: int, deadzone: float = 0.08) -> float:
    v = (max(0, min(65535, val)) - 32767.5) / 32767.5
    if abs(v) < deadzone:
        return 0.0
    return max(-1.0, min(1.0, v))


def norm_to_pwm(norm: float) -> int:
    return int(round(max(1000.0, min(2000.0, 1500.0 + norm * 500.0))))


def main():
    xinput, dll_name = load_xinput()
    winmm = load_winmm()
    if xinput is None and winmm is None:
        print("[ERROR] Khong tim thay XInput hay WinMM tren Windows.")
        sys.exit(1)

    target = ("127.0.0.1", 14555)
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)

    print("====================================================")
    print(f" Xbox/Gamepad -> Aero-Rust GCS RC Bridge ({dll_name or 'WinMM'})")
    print(f" Streaming 60Hz UDP -> {target[0]}:{target[1]}")
    print("----------------------------------------------------")
    print(" Left Stick : Yaw (X) / Throttle (Y)")
    print(" Right Stick: Roll (X) / Pitch (Y)")
    print(" A = SA (Arm) | B = SB (Mode) | X = SC | Y = SD")
    print(" LB = SE (Momentary) | LT/RT = S1 Rotary")
    print(" Nhan Ctrl+C de dung.")
    print("====================================================")

    sa_arm = False
    sb_idx = 0
    sc_idx = 0
    sd_on = False
    prev_buttons = 0
    three_pos = (1000, 1500, 2000)

    state = XInputState()
    joy_info = JoyInfoEx()
    joy_info.dwSize = ctypes.sizeof(JoyInfoEx)
    joy_info.dwFlags = 0xFF
    active_source = None

    try:
        while True:
            got_frame = False
            lx = ly = rx = ry = 0.0
            s1_norm = 0.0
            btns = 0
            lb_held = False

            # 1. Try XInput slots 0..3
            if xinput is not None:
                for slot in range(4):
                    if xinput.XInputGetState(slot, ctypes.byref(state)) == 0:
                        gp = state.Gamepad
                        lx = norm_axis(gp.sThumbLX)
                        ly = norm_axis(gp.sThumbLY)
                        rx = norm_axis(gp.sThumbRX)
                        ry = norm_axis(gp.sThumbRY)
                        s1_norm = (gp.bRightTrigger - gp.bLeftTrigger) / 255.0
                        btns = gp.wButtons & (BTN_A | BTN_B | BTN_X | BTN_Y)
                        lb_held = bool(gp.wButtons & BTN_LB)
                        src = f"XInput #{slot}"
                        if active_source != src:
                            print(f"[OK] Da nhan tay cam qua {src}! Dang gui UDP sang GCS...")
                            active_source = src
                        got_frame = True
                        break

            # 2. Fallback to WinMM joyGetPosEx slots 0..15
            if not got_frame and winmm is not None:
                for slot in range(16):
                    if winmm.joyGetPosEx(slot, ctypes.byref(joy_info)) == 0:
                        lx = norm_u16_axis(joy_info.dwXpos)
                        ly = -norm_u16_axis(joy_info.dwYpos)
                        rx = norm_u16_axis(joy_info.dwUpos)
                        ry = -norm_u16_axis(joy_info.dwRpos)
                        s1_norm = norm_u16_axis(joy_info.dwZpos)
                        b = joy_info.dwButtons
                        btns = ((1 if (b & 1) else 0) * BTN_A
                                | (1 if (b & 2) else 0) * BTN_B
                                | (1 if (b & 4) else 0) * BTN_X
                                | (1 if (b & 8) else 0) * BTN_Y)
                        lb_held = bool(b & 16)
                        src = f"WinMM #{slot}"
                        if active_source != src:
                            print(f"[OK] Da nhan tay cam qua {src}! Dang gui UDP sang GCS...")
                            active_source = src
                        got_frame = True
                        break

            if not got_frame:
                if active_source is not None:
                    print("[WARN] Mat ket noi tay cam...")
                    active_source = None
                else:
                    print("[WAIT] Chua thay tay cam nao tren Windows (hay cam USB / bat Bluetooth Xbox)...", end="\r")
                time.sleep(0.25)
                continue

            rising = btns & (~prev_buttons)
            prev_buttons = btns

            if rising & BTN_A:
                sa_arm = not sa_arm
            if rising & BTN_B:
                sb_idx = (sb_idx + 1) % 3
            if rising & BTN_X:
                sc_idx = (sc_idx + 1) % 3
            if rising & BTN_Y:
                sd_on = not sd_on

            ch = [1500] * 16
            ch[0] = norm_to_pwm(rx)
            ch[1] = norm_to_pwm(ry)
            ch[2] = norm_to_pwm(ly)
            ch[3] = norm_to_pwm(lx)
            ch[4] = 2000 if sa_arm else 1000          # CH5 -> SA
            ch[5] = three_pos[sb_idx]                 # CH6 -> SB
            ch[6] = three_pos[sc_idx]                 # CH7 -> SC
            ch[7] = 2000 if sd_on else 1000           # CH8 -> SD
            ch[8] = 2000 if lb_held else 1000         # CH9 -> SE
            ch[9] = norm_to_pwm(s1_norm)              # CH10 -> S1

            payload = ("XBOX_RC:" + ",".join(str(v) for v in ch)).encode("ascii")
            sock.sendto(payload, target)
            time.sleep(1.0 / 60.0)
    except KeyboardInterrupt:
        print("\n[EXIT] Da dung Xbox RC Bridge.")


if __name__ == "__main__":
    main()
