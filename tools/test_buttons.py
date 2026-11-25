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

print("Listening for SA or SD toggle for 6 seconds...")
start = time.time()
last_b = 0
found_events = []
while time.time() - start < 6.0:
    if winmm.joyGetPosEx(0, ctypes.byref(info)) == 0:
        if info.dwButtons != last_b:
            b_list = [i + 1 for i in range(32) if (info.dwButtons & (1 << i))]
            found_events.append(f"Buttons bitmask: {bin(info.dwButtons)} -> Active Button IDs: {b_list}")
            last_b = info.dwButtons
    time.sleep(0.02)

if found_events:
    for e in found_events:
        print(" ", e)
else:
    print("NO_BUTTON_CHANGE")
