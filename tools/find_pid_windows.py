import win32gui
import win32process

target_pid = 16368

def cb(h, _):
    _, pid = win32process.GetWindowThreadProcessId(h)
    if pid == target_pid:
        print(f"HWND {h}: visible={win32gui.IsWindowVisible(h)}, text='{win32gui.GetWindowText(h)}'")

win32gui.EnumWindows(cb, None)
print("Done enumeration.")
