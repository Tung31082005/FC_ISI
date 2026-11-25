import ctypes
import ctypes.wintypes
import time

winmm = ctypes.windll.winmm

class JOYINFOEX(ctypes.Structure):
    _fields_ = [
        ('dwSize', ctypes.wintypes.DWORD),
        ('dwFlags', ctypes.wintypes.DWORD),
        ('dwXpos', ctypes.wintypes.DWORD),
        ('dwYpos', ctypes.wintypes.DWORD),
        ('dwZpos', ctypes.wintypes.DWORD),
        ('dwRpos', ctypes.wintypes.DWORD),
        ('dwUpos', ctypes.wintypes.DWORD),
        ('dwVpos', ctypes.wintypes.DWORD),
        ('dwButtons', ctypes.wintypes.DWORD),
        ('dwButtonNumber', ctypes.wintypes.DWORD),
        ('dwPOV', ctypes.wintypes.DWORD),
        ('dwReserved1', ctypes.wintypes.DWORD),
        ('dwReserved2', ctypes.wintypes.DWORD),
    ]

info = JOYINFOEX()
info.dwSize = 52
info.dwFlags = 0xFF

if winmm.joyGetPosEx(0, ctypes.byref(info)) != 0:
    print("Error: Joystick 0 not connected.")
    exit(1)

print("START_MONITORING: GAT CONG TAC SA HOAC SB TRONG 8 GIAY TOI...")
last_x, last_y, last_z = info.dwXpos, info.dwYpos, info.dwZpos
last_r, last_u, last_v = info.dwRpos, info.dwUpos, info.dwVpos
last_btns = info.dwButtons

start = time.time()
events = []
while time.time() - start < 8.0:
    if winmm.joyGetPosEx(0, ctypes.byref(info)) == 0:
        changed = False
        msg = []
        if abs(info.dwXpos - last_x) > 1000:
            msg.append(f"X={info.dwXpos}")
            last_x = info.dwXpos
        if abs(info.dwYpos - last_y) > 1000:
            msg.append(f"Y={info.dwYpos}")
            last_y = info.dwYpos
        if abs(info.dwZpos - last_z) > 1000:
            msg.append(f"Z={info.dwZpos}")
            last_z = info.dwZpos
        if abs(info.dwRpos - last_r) > 1000:
            msg.append(f"R={info.dwRpos}")
            last_r = info.dwRpos
        if abs(info.dwUpos - last_u) > 1000:
            msg.append(f"U={info.dwUpos}")
            last_u = info.dwUpos
        if abs(info.dwVpos - last_v) > 1000:
            msg.append(f"V={info.dwVpos}")
            last_v = info.dwVpos
        if info.dwButtons != last_btns:
            pressed = [i + 1 for i in range(32) if (info.dwButtons & (1 << i))]
            msg.append(f"Buttons={bin(info.dwButtons)} (IDs: {pressed})")
            last_btns = info.dwButtons
        
        if msg:
            t = time.time() - start
            events.append(f"[{t:.2f}s] " + ", ".join(msg))
    time.sleep(0.03)

if events:
    print(f"Captured {len(events)} events:")
    for e in events:
        print(" ", e)
else:
    print("NO_EVENTS: Khong co bat ky nut hay truc nao thay doi trong 8 giay qua.")
