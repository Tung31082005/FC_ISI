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

print("Current snapshot:")
print(f"  Axes: X={info.dwXpos}, Y={info.dwYpos}, Z={info.dwZpos}, R={info.dwRpos}, U={info.dwUpos}, V={info.dwVpos}")
pressed = [i + 1 for i in range(32) if (info.dwButtons & (1 << i))]
print(f"  Buttons bitmask: {bin(info.dwButtons)} | Pressed IDs: {pressed}")
