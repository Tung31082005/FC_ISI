import ctypes
import win32gui
import win32ui
import win32con
from PIL import Image

def test_capture():
    windows = []
    def cb(h, _):
        if win32gui.IsWindowVisible(h):
            t = win32gui.GetWindowText(h)
            if "aero-rust gcs" in t.lower():
                windows.append((h, t))
    win32gui.EnumWindows(cb, None)
    
    print(f"Found {len(windows)} candidate windows:")
    for h, t in windows:
        print(f"  HWND: {h}, title: '{t}'")
        rect = win32gui.GetWindowRect(h)
        w = rect[2] - rect[0]
        h_sz = rect[3] - rect[1]
        print(f"  Rect: w={w}, h={h_sz}")
        
        hwndDC = win32gui.GetWindowDC(h)
        mfcDC  = win32ui.CreateDCFromHandle(hwndDC)
        saveDC = mfcDC.CreateCompatibleDC()
        saveBitMap = win32ui.CreateBitmap()
        saveBitMap.CreateCompatibleBitmap(mfcDC, w, h_sz)
        saveDC.SelectObject(saveBitMap)
        
        user32 = ctypes.windll.user32
        res = user32.PrintWindow(h, saveDC.GetSafeHdc(), 2)
        if not res:
            res = user32.PrintWindow(h, saveDC.GetSafeHdc(), 0)
            
        bmpinfo = saveBitMap.GetInfo()
        bmpstr = saveBitMap.GetBitmapBits(True)
        im = Image.frombuffer('RGBA', (bmpinfo['bmWidth'], bmpinfo['bmHeight']), bmpstr, 'raw', 'BGRA', 0, 1)
        
        win32gui.DeleteObject(saveBitMap.GetHandle())
        saveDC.DeleteDC()
        mfcDC.DeleteDC()
        win32gui.ReleaseDC(h, hwndDC)
        
        out_path = rf"C:\Users\TungNguyen\.gemini\antigravity\brain\655cb56e-e9a0-4c03-9fbd-d2daad0b9008\gcs_verified_audit.png"
        im.save(out_path)
        print(f"Saved {h} to {out_path}, size={w}x{h_sz}, res={res}, extrema={im.convert('L').getextrema()}")

if __name__ == "__main__":
    test_capture()
