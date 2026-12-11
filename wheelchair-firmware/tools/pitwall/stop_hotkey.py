r"""Middle mouse button ANYWHERE on this laptop = send the chair STOP (Charles, showcase 2026-12-10).

    pythonw tools\pitwall\stop_hotkey.py        # started by tools\pitwall\booth_browser.ps1; one copy only

A low-level Windows mouse hook: every middle-button press, whatever window has focus, POSTs Pit Wall's
/api/stop (which sends the chair 0x0E 'STOP' through the tap's bridge: firmware f0f38cf7+ disarms with the
safety brake). The click still goes to the window under the mouse as usual.
Sounds, so you know without looking: one short high beep = the chair got it (it was sending data);
two low beeps = NOT delivered (no Bluetooth link, or Pit Wall not running): use the e-stop.
Log: logs\pitwall\stop_hotkey.log. Stop it from Task Manager (pythonw.exe) if it is ever in the way.
"""
import ctypes
import ctypes.wintypes as wt
import datetime as dt
import json
import os
import threading
import time
import urllib.request
import winsound

URL = "http://127.0.0.1:7788/api/stop"
HERE = os.path.dirname(os.path.abspath(__file__))
LOG = os.path.join(HERE, "..", "..", "logs", "pitwall", "stop_hotkey.log")
WH_MOUSE_LL, WM_MBUTTONDOWN = 14, 0x0207
DEBOUNCE_S = 0.6

user32, kernel32 = ctypes.WinDLL("user32", use_last_error=True), ctypes.WinDLL("kernel32", use_last_error=True)
LRESULT = ctypes.c_ssize_t
HOOKPROC = ctypes.WINFUNCTYPE(LRESULT, ctypes.c_int, wt.WPARAM, wt.LPARAM)
user32.SetWindowsHookExW.argtypes = (ctypes.c_int, HOOKPROC, wt.HINSTANCE, wt.DWORD)
user32.SetWindowsHookExW.restype = wt.HHOOK
user32.CallNextHookEx.argtypes = (wt.HHOOK, ctypes.c_int, wt.WPARAM, wt.LPARAM)
user32.CallNextHookEx.restype = LRESULT
user32.GetMessageW.argtypes = (ctypes.POINTER(wt.MSG), wt.HWND, wt.UINT, wt.UINT)
kernel32.CreateMutexW.argtypes = (ctypes.c_void_p, wt.BOOL, wt.LPCWSTR)
kernel32.CreateMutexW.restype = wt.HANDLE


def log(text):
    os.makedirs(os.path.dirname(LOG), exist_ok=True)
    with open(LOG, "a", encoding="utf-8") as f:
        f.write(f"{dt.datetime.now().isoformat(timespec='milliseconds')} {text}\n")


last = 0.0


def send_stop():
    ok, why = False, ""
    try:
        req = urllib.request.Request(URL, data=json.dumps(dict(source="middle-click (anywhere)")).encode(),
                                     headers={"X-PitWall": "1", "Content-Type": "application/json"})
        r = json.loads(urllib.request.urlopen(req, timeout=3).read())
        ok, why = bool(r.get("ok")), r.get("error", "")
    except Exception as ex:  # Pit Wall down: say so loudly
        why = f"Pit Wall not reachable: {ex}"
    log(("STOP delivered" if ok else "STOP NOT delivered: " + why))
    if ok:
        winsound.Beep(1600, 160)
    else:
        winsound.Beep(420, 350); time.sleep(0.08); winsound.Beep(420, 350)


@HOOKPROC
def hook(code, wparam, lparam):
    global last
    if code >= 0 and wparam == WM_MBUTTONDOWN and time.time() - last > DEBOUNCE_S:
        last = time.time()
        threading.Thread(target=send_stop, daemon=True).start()   # never block the hook (Windows drops slow ones)
    return user32.CallNextHookEx(None, code, wparam, lparam)


def main():
    kernel32.CreateMutexW(None, False, "Local\\LEAN-stop-hotkey")
    if ctypes.get_last_error() == 183:   # ERROR_ALREADY_EXISTS: one copy is enough
        return
    h = user32.SetWindowsHookExW(WH_MOUSE_LL, hook, None, 0)
    if not h:
        log(f"could not install the mouse hook (error {ctypes.get_last_error()})")
        return
    log("middle-click STOP armed")
    msg = wt.MSG()
    while user32.GetMessageW(ctypes.byref(msg), None, 0, 0) > 0:
        user32.TranslateMessage(ctypes.byref(msg))
        user32.DispatchMessageW(ctypes.byref(msg))


if __name__ == "__main__":
    main()
