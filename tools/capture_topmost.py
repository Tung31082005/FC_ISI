import time
import win32gui
import win32ui
import win32con
from PIL import Image

def capture_topmost(title_substr, output_path):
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
    
    # Make topmost and restore
    win32gui.ShowWindow(hwnd, win32con.SW_RESTORE)
    win32gui.SetWindowPos(hwnd, win32con.HWND_TOPMOST, 0, 0, 0, 0, win32con.SWP_NOMOVE | win32con.SWP_NOSIZE | win32con.SWP_SHOWWINDOW)
    time.sleep(1.0)
    
    rect = win32gui.GetWindowRect(hwnd)
    w = rect[2] - rect[0]
    h = rect[3] - rect[1]
    print(f"Window rect: {rect}, w={w}, h={h}")
    
    # Screen DC (GetDC(0))
    hdesktop = win32gui.GetDesktopWindow()
    screenDC = win32gui.GetDC(0)
    mfc_screenDC = win32ui.CreateDCFromHandle(screenDC)
    saveDC = mfc_screenDC.CreateCompatibleDC()
    
    saveBitMap = win32ui.CreateBitmap()
    saveBitMap.CreateCompatibleBitmap(mfc_screenDC, w, h)
    saveDC.SelectObject(saveBitMap)
    
    # Pure SRCCOPY without CAPTUREBLT
    saveDC.BitBlt((0, 0), (w, h), mfc_screenDC, (rect[0], rect[1]), win32con.SRCCOPY)
    
    bmpinfo = saveBitMap.GetInfo()
    bmpstr = saveBitMap.GetBitmapBits(True)
    im = Image.frombuffer('RGBA', (bmpinfo['bmWidth'], bmpinfo['bmHeight']), bmpstr, 'raw', 'BGRA', 0, 1)
    
    # Un-topmost
    win32gui.SetWindowPos(hwnd, win32con.HWND_NOTOPMOST, 0, 0, 0, 0, win32con.SWP_NOMOVE | win32con.SWP_NOSIZE)
    
    win32gui.DeleteObject(saveBitMap.GetHandle())
    saveDC.DeleteDC()
    mfc_screenDC.DeleteDC()
    win32gui.ReleaseDC(0, screenDC)
    
    im.save(output_path)
    print(f"Captured screen pixels to {output_path} (size: {w}x{h})")
    return True

if __name__ == "__main__":
    capture_topmost("Aero-Rust GCS", r"C:\Users\TungNguyen\.gemini\antigravity\brain\655cb56e-e9a0-4c03-9fbd-d2daad0b9008\gcs_verified_audit.png")
