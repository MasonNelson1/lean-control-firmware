r"""One-click flash: build what is in the working tree, upload it to the Teensy
over USB, and confirm the chair is running it.

    python -X utf8 wheelchair-firmware\tools\flash.py

Chair off (battery switch), USB plugged in. Prints one clear line at the end:
FLASH OK with the build stamp the chair itself reports, or FLASH FAILED with why.
Exit code 0 only when the chair reported the new stamp.

The first upload attempt after plugging in usually fails with "error writing to
Teensy" (the loader has just rebooted it into its bootloader); the retry goes
through. That is why this tries up to three times.
"""

import os
import re
import shutil
import subprocess
import sys
import time

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)
TEENSY_VID = "16C0"


def say(text):
    print(time.strftime("%H:%M:%S"), text, flush=True)


def teensy_port():
    try:
        from serial.tools import list_ports
    except ImportError:
        return None
    for p in list_ports.comports():
        if TEENSY_VID in (p.hwid or "").upper():
            return p.device
    return None


def plugged():
    """True if Windows sees a Teensy, as a serial port or in its bootloader."""
    if teensy_port():
        return True
    try:
        out = subprocess.run(
            ["powershell", "-NoProfile", "-Command",
             "(Get-PnpDevice -PresentOnly -ErrorAction SilentlyContinue | "
             "Where-Object { $_.InstanceId -match 'VID_16C0' } | Measure-Object).Count"],
            capture_output=True, text=True, timeout=20).stdout.strip()
        return out.isdigit() and int(out) > 0
    except Exception:
        return False


def pio():
    found = shutil.which("pio")
    if found:
        return found
    guess = os.path.join(os.path.expanduser("~"), ".local", "bin", "pio.exe")
    return guess if os.path.exists(guess) else "pio"


def build_stamp():
    try:
        text = open(os.path.join(ROOT, "src", "build_stamp.h"), encoding="utf-8").read()
        m = re.search(r"BUILD_STAMP 0x([0-9a-fA-F]+)", text)
        return m.group(1).lower() if m else None
    except OSError:
        return None


def chair_stamp(seconds=12):
    """The stamp in the chair's own DBG BOOT line, read over the USB cable."""
    try:
        import serial
    except ImportError:
        return None
    end = time.time() + seconds
    while time.time() < end:
        port = teensy_port()
        if not port:
            time.sleep(0.5)
            continue
        try:
            with serial.Serial(port, 115200, timeout=1) as s:
                buf = b""
                while time.time() < end:
                    buf += s.read(4096)
                    found = re.findall(rb"DBG BOOT stamp=([0-9a-f]+)", buf)
                    if found:
                        return found[-1].decode()
        except Exception:
            time.sleep(0.5)
    return None


def main():
    os.chdir(ROOT)
    started = time.time()
    if not plugged():
        say("FLASH FAILED: no Teensy on USB. Chair off, cable in, then click again.")
        return 2

    say("Building...")
    build = subprocess.run([pio(), "run"], capture_output=True, text=True)
    if build.returncode != 0:
        tail = "\n".join((build.stdout + build.stderr).splitlines()[-15:])
        print(tail)
        say("FLASH FAILED: the build did not compile. Nothing was uploaded.")
        return 1
    want = build_stamp()
    say(f"Built. Stamp {want}. Uploading...")

    ok = False
    for attempt in (1, 2, 3):
        up = subprocess.run([pio(), "run", "-t", "upload"], capture_output=True, text=True)
        if up.returncode == 0 and "SUCCESS" in up.stdout:
            ok = True
            break
        say(f"  upload attempt {attempt} did not take, trying again...")
        time.sleep(3)
    if not ok:
        say("FLASH FAILED: three upload attempts failed. Unplug and replug the cable, then click again.")
        return 1

    say("Uploaded. Asking the chair which build it is running...")
    got = chair_stamp()
    took = time.time() - started
    if got == want:
        say(f"FLASH OK: the chair reports build {got}. ({took:.0f} s) Unplug and switch the battery on.")
        return 0
    if got:
        say(f"FLASH FAILED: the chair reports build {got}, expected {want}. Click again.")
        return 1
    say(f"FLASH UNCONFIRMED: uploaded build {want}, but the chair did not report its stamp over USB. "
        "Watch for the four mode LEDs chasing three times as it boots.")
    return 3


if __name__ == "__main__":
    sys.exit(main())
