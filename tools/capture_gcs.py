import time
import win32gui
import win32ui
import win32con
from PIL import Image

def capture_window_dc(title_substr, output_path):
    hwnd = None
    def enum_cb(h, _):
        nonlocal hwnd
        if win32gui.IsWindowVisible(h):
            title = win32gui.GetWindowText(h)
            if title_substr.lower() in title.lower():
                hwnd = h
    win32gui.EnumWindows(enum_cb, None)
    
    if not hwnd:
        print(f"Window with title containing '{title_substr}' not found!")
        return False
        
    print(f"Found window: {win32gui.GetWindowText(hwnd)} (hwnd: {hwnd})")
    
    rect = win32gui.GetClientRect(hwnd)
    w = rect[2] - rect[0]
    h = rect[3] - rect[1]
    print(f"Client rect: w={w}, h={h}")
    
    hwndDC = win32gui.GetDC(hwnd)
    mfcDC  = win32ui.CreateDCFromHandle(hwndDC)
    saveDC = mfcDC.CreateCompatibleDC()
    
    saveBitMap = win32ui.CreateBitmap()
    saveBitMap.CreateCompatibleBitmap(mfcDC, w, h)
    saveDC.SelectObject(saveBitMap)
    
    # BitBlt from the window DC directly without CAPTUREBLT
    res = saveDC.BitBlt((0, 0), (w, h), mfcDC, (0, 0), win32con.SRCCOPY)
    print(f"BitBlt result: {res}")
    
    bmpinfo = saveBitMap.GetInfo()
    bmpstr = saveBitMap.GetBitmapBits(True)
    im = Image.frombuffer('RGBA', (bmpinfo['bmWidth'], bmpinfo['bmHeight']), bmpstr, 'raw', 'BGRA', 0, 1)
    
    win32gui.DeleteObject(saveBitMap.GetHandle())
    saveDC.DeleteDC()
    mfcDC.DeleteDC()
    win32gui.ReleaseDC(hwnd, hwndDC)
    
    im.save(output_path)
    print(f"Saved capture to: {output_path} (size: {w}x{h})")
    return True

if __name__ == "__main__":
    capture_window_dc("Aero-Rust GCS", r"C:\Users\TungNguyen\.gemini\antigravity\brain\655cb56e-e9a0-4c03-9fbd-d2daad0b9008\gcs_verified_audit.png")
