import win32gui
import win32process

def cb(h, _):
    t = win32gui.GetWindowText(h)
    _, pid = win32process.GetWindowThreadProcessId(h)
    if t:
        try:
            print(f"PID {pid}: {t}")
        except:
            pass

win32gui.EnumWindows(cb, None)
