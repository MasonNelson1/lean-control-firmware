r"""One-click flash: build the firmware that has been readied, upload it to the
Teensy over USB, and confirm the chair is running it.

Which firmware: tools\flash_target.json (not in git) names the folder to build
from, the stamp that build must have, and one line on what it is. Whoever
readies a build writes that file. The button then cannot flash the wrong tree:
if the folder builds to a different stamp, nothing is uploaded. Without the
file it builds this working tree, as it always did.

Every click adds one line to logs\flash.log: time, stamp expected, stamp built,
stamp the chair reported, and the result.

    python -X utf8 wheelchair-firmware\tools\flash.py       (Windows)
    python3 tools/flash.py                                (Linux, from wheelchair-firmware/)

flash_target.json is laptop-specific (an absolute path). If the folder it names
does not exist here (another laptop, a fresh clone), this checkout is built
instead and its expected stamp is ignored.

Chair off (battery switch), USB plugged in. Prints one clear line at the end:
FLASH OK with the build stamp the chair itself reports, or FLASH FAILED with why.
Exit code 0 only when the chair reported the new stamp.

The first upload attempt after plugging in usually fails with "error writing to
Teensy" (the loader has just rebooted it into its bootloader); the retry goes
through. That is why this tries up to three times.
"""

import json
import os
import re
import subprocess
import sys
import time

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)
sys.path.insert(0, HERE)
import chair_link  # noqa: E402

TARGET = os.path.join(HERE, "flash_target.json")
LOG = os.path.join(ROOT, "logs", "flash.log")


def target():
    """(folder to build in, stamp it must have or None, what it is)."""
    try:
        t = json.load(open(TARGET, encoding="utf-8"))
        folder, expect, what = t["dir"], (t.get("expect") or "").lower() or None, t.get("what", "")
    except (OSError, ValueError, KeyError):
        return ROOT, None, "this working tree (no flash_target.json)"
    if not os.path.isdir(folder):
        # Written on another laptop (e.g. a Windows path on Linux): this checkout is what's here.
        return ROOT, None, f"this working tree (flash_target.json names {folder}, which is not on this laptop)"
    return folder, expect, what


def record(result, expect, built, chair, what):
    try:
        os.makedirs(os.path.dirname(LOG), exist_ok=True)
        with open(LOG, "a", encoding="utf-8", newline="\n") as f:
            f.write(f"{time.strftime('%Y-%m-%d %H:%M:%S')} {result} expect={expect} built={built} "
                    f"chair={chair} what={what}\n")
    except OSError:
        pass


def say(text):
    print(time.strftime("%H:%M:%S"), text, flush=True)


def teensy_port():
    return chair_link.teensy_serial_port()


def plugged():
    """True if this laptop sees a Teensy, as a serial port or in its bootloader."""
    return chair_link.teensy_plugged()


def pio():
    return chair_link.find_pio()


def build_stamp(root=ROOT):
    try:
        text = open(os.path.join(root, "src", "build_stamp.h"), encoding="utf-8").read()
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


def pull_sd(src):
    """Before anything is uploaded: copy the SD card's ride logs to logs\\sd over
    the same cable (tools\\sd_pull.py; files already here are skipped) and decode
    them to CSV. A failed pull never stops the flash: the card keeps its files."""
    tool = os.path.join(src, "tools", "sd_pull.py")
    if not os.path.exists(tool):
        tool = os.path.join(HERE, "sd_pull.py")
    if not os.path.exists(tool) or not teensy_port():
        say("SD pull skipped (no pull tool, or the Teensy is in its bootloader). The card keeps its files.")
        record("PULL-skipped", None, None, None, "")
        return False
    say("Pulling the SD card's ride logs first...")
    try:
        out = subprocess.run([sys.executable, "-X", "utf8", tool, "--dir", os.path.join(ROOT, "logs", "sd")],
                             capture_output=True, text=True, timeout=900)
        last = (out.stdout.strip().splitlines() or ["PULL FAILED: no output"])[-1]
    except subprocess.TimeoutExpired:
        last = "PULL FAILED: took over 15 minutes"
    say("  " + last.split(" ", 1)[-1] if last[:2].isdigit() else "  " + last)
    record("PULL " + ("OK" if "PULL OK" in last else "FAILED"), None, None, None, last[-160:])
    return "PULL OK" in last


def main():
    src, expect, what = target()
    started = time.time()
    say(f"Build to flash: {expect or '(whatever this tree builds)'}  {what}")
    if not os.path.isdir(src):
        say(f"FLASH FAILED: the folder in flash_target.json does not exist: {src}")
        record("FAILED-no-folder", expect, None, None, what)
        return 1
    os.chdir(src)
    if not plugged():
        say("FLASH FAILED: no Teensy on USB. Chair off, cable in, then click again."
            + (" (Linux: lsusb should list 16c0.)" if chair_link.LINUX else ""))
        record("FAILED-no-teensy", expect, None, None, what)
        return 2

    pulled = pull_sd(src)
    say("Building...")
    build = subprocess.run([pio(), "run"], capture_output=True, text=True)
    if build.returncode != 0:
        tail = "\n".join((build.stdout + build.stderr).splitlines()[-15:])
        print(tail)
        say("FLASH FAILED: the build did not compile. Nothing was uploaded.")
        record("FAILED-build", expect, None, None, what)
        return 1
    want = build_stamp(src)
    if expect and want != expect:
        say(f"FLASH FAILED: that folder builds {want}, not the {expect} that was readied. Nothing was uploaded. "
            "Tell Claude.")
        record("FAILED-wrong-source", expect, want, None, what)
        return 1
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
        print("\n".join((up.stdout + up.stderr).splitlines()[-12:]))
        hint = (" On Linux a permissions error means the Teensy udev rule is missing: bash tools/linux_setup.sh."
                if chair_link.LINUX else "")
        say("FLASH FAILED: three upload attempts failed. Unplug and replug the cable, then click again." + hint)
        record("FAILED-upload", expect, want, None, what)
        return 1

    say("Uploaded. Asking the chair which build it is running...")
    got = chair_stamp()
    took = time.time() - started
    if got == want:
        say(f"FLASH OK: the chair reports build {got}. ({took:.0f} s) Unplug and switch the battery on.")
        record("OK", expect, want, got, what)
        return 0
    if got:
        say(f"FLASH FAILED: the chair reports build {got}, expected {want}. Click again.")
        record("FAILED-chair-differs", expect, want, got, what)
        return 1
    say(f"FLASH UNCONFIRMED: uploaded build {want}, but the chair did not report its stamp over USB. "
        "Watch for the four mode LEDs chasing three times as it boots.")
    record("UNCONFIRMED", expect, want, None, what)
    return 3


if __name__ == "__main__":
    sys.exit(main())
