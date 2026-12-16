"""Is this laptop ready to tune the chair? One line per check: PASS, WARN or
FAIL, and a fix line under anything that isn't PASS. Exit 1 on any FAIL.

    python3 tools/doctor.py              # setup checks (seconds)
    python3 tools/doctor.py --build      # ...and `pio run` must build the firmware (first time: minutes, downloads)
    python3 tools/doctor.py --tests      # ...and the native C++ and tools tests must pass
    python3 tools/doctor.py --usb        # a Teensy on USB is required (FAIL, not WARN, when missing)
    python3 tools/doctor.py --bt         # open the Bluetooth link and wait for telemetry (chair on)

Linux-only checks (udev, groups, BlueZ, pairing) are skipped on Windows.
Stdlib only, so it runs before setup: run it with the Python you'll use for the
tools (on Linux: .venv/bin/python after tools/linux_setup.sh).
"""

import argparse
import os
import shutil
import socket
import subprocess
import sys
import time

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)
sys.path.insert(0, HERE)
import chair_link as cl  # noqa: E402

RESULTS = []
PY = "python -X utf8" if cl.WINDOWS else (".venv/bin/python" if os.path.isfile(os.path.join(ROOT, ".venv", "bin", "python"))
                                           else "python3")


def check(status, name, detail="", fix=""):
    RESULTS.append(status)
    print(f"{status:4}  {name}" + (f": {detail}" if detail else ""), flush=True)
    if fix and status != "PASS":
        print(f"      fix: {fix}", flush=True)


def run(cmd, timeout, cwd=ROOT):
    try:
        p = subprocess.run(cmd, cwd=cwd, capture_output=True, text=True, timeout=timeout,
                           stdin=subprocess.DEVNULL, encoding="utf-8", errors="replace")
        return p.returncode, p.stdout + p.stderr
    except FileNotFoundError:
        return None, f"{cmd[0]}: not found"
    except subprocess.TimeoutExpired:
        return None, f"timed out after {timeout} s"
    except OSError as e:
        return None, str(e)


def tail(text, n=8):
    return "\n".join("        " + line for line in text.strip().splitlines()[-n:])


# ---------------------------------------------------------------- checks
def python_checks():
    v = sys.version_info
    check("PASS" if v >= (3, 9) else "FAIL", "python", f"{sys.executable} {v.major}.{v.minor}.{v.micro}",
          "Python 3.9 or newer: sudo apt install python3")
    try:
        import serial  # noqa: F401
        check("PASS", "pyserial", serial.VERSION if hasattr(serial, "VERSION") else "")
    except ImportError:
        check("FAIL", "pyserial", f"not installed for {sys.executable}",
              "bash tools/linux_setup.sh  (then use .venv/bin/python)" if cl.LINUX else "pip install pyserial")
    if cl.LINUX:
        check("PASS" if cl.has_rfcomm() else "FAIL", "Bluetooth sockets in this Python",
              "AF_BLUETOOTH available" if cl.has_rfcomm() else f"{sys.executable} was built without BlueZ",
              "use /usr/bin/python3 or the .venv tools/linux_setup.sh makes from it (uv/pyenv Pythons lack it)")


def pio_checks(build):
    pio = cl.find_pio()
    code, out = run([pio, "--version"], 60)
    if code != 0:
        check("FAIL", "PlatformIO (pio)", out.strip().splitlines()[-1] if out.strip() else "not found",
              "bash tools/linux_setup.sh" if not cl.WINDOWS else "uv tool install platformio")
        return
    check("PASS", "PlatformIO (pio)", f"{pio} ({out.strip().splitlines()[-1]})")
    if build:
        print("      building (first run downloads the Teensy toolchain; can take minutes)...", flush=True)
        code, out = run([pio, "run"], 1800)
        if code == 0:
            stamp = ""
            try:
                text = open(os.path.join(ROOT, "src", "build_stamp.h"), encoding="utf-8").read()
                stamp = text.split("BUILD_STAMP 0x")[1].split("UL")[0]
            except (OSError, IndexError):
                pass
            check("PASS", "pio run builds the firmware", f"stamp {stamp}" if stamp else "")
        else:
            check("FAIL", "pio run builds the firmware", "build failed:\n" + tail(out), "read the error above")


def test_checks(run_tests):
    sys.path.insert(0, HERE)
    try:
        import run_tests as rt
        cxx, kind = rt.pick_compiler(os.environ.get("LEAN_CXX"))
    except Exception as e:  # noqa: BLE001  (a broken runner should be reported, not crash the doctor)
        check("FAIL", "native test compiler", f"run_tests.py: {e}")
        return
    if not cxx:
        check("FAIL", "native test compiler", "no g++/clang++/zig",
              "sudo apt install g++" if not cl.WINDOWS else "uv tool install ziglang")
        return
    check("PASS", "native test compiler", " ".join(cxx))
    if run_tests:
        for suite in ("native", "tools"):
            print(f"      running tools/run_tests.py {suite}...", flush=True)
            code, out = run([sys.executable, "-X", "utf8", os.path.join(HERE, "run_tests.py"), suite], 1800)
            last = out.strip().splitlines()[-1] if out.strip() else ""
            check("PASS" if code == 0 else "FAIL", f"{suite} tests", last if code == 0 else "\n" + tail(out, 15),
                  f"{PY} tools/run_tests.py {suite}")


def usb_checks(required):
    port = cl.teensy_serial_port()
    if port:
        check("PASS", "Teensy on USB", f"serial port {port}")
    elif cl.teensy_plugged():
        check("PASS", "Teensy on USB", "seen (bootloader or no serial port yet)")
    else:
        check("FAIL" if required else "WARN", "Teensy on USB", "none seen",
              "chair off (battery switch / e-stop), USB cable from the Teensy to this laptop"
              + ("; `lsusb | grep 16c0` should list it" if cl.LINUX else ""))
    if cl.LINUX and port:
        ok = os.access(port, os.R_OK | os.W_OK)
        check("PASS" if ok else "FAIL", f"permission to open {port}", "read/write" if ok else "denied",
              "install the udev rule and/or join dialout: bash tools/linux_setup.sh --sudo, then replug / re-login")


def linux_checks():
    rule_dirs = ["/etc/udev/rules.d", "/lib/udev/rules.d", "/usr/lib/udev/rules.d"]
    rule = None
    for d in rule_dirs:
        try:
            names = sorted(os.listdir(d))
        except OSError:
            continue
        for n in names:
            try:
                if n.endswith(".rules") and "16c0" in open(os.path.join(d, n), errors="replace").read().lower():
                    rule = os.path.join(d, n)
                    break
            except OSError:
                pass
        if rule:
            break
    check("PASS" if rule else "FAIL", "Teensy udev rule", rule or "no rule for vendor 16c0",
          "sudo cp tools/00-teensy.rules /etc/udev/rules.d/ && sudo udevadm control --reload-rules "
          "&& sudo udevadm trigger  (then replug)")

    try:
        import grp
        mine = {grp.getgrgid(g).gr_name for g in os.getgroups()}
        exist = {g.gr_name for g in grp.getgrall()}
    except (ImportError, KeyError):
        mine, exist = set(), set()
    wanted = [g for g in ("dialout", "plugdev") if g in exist]
    missing = [g for g in wanted if g not in mine]
    status = "PASS" if not missing else ("WARN" if rule else "FAIL")
    check(status, "user groups", "in " + ", ".join(wanted) if not missing else "not in " + ", ".join(missing),
          f"sudo usermod -aG {','.join(missing)} $USER, then log out and in"
          + (" (optional: the udev rule already opens the Teensy to everyone)" if rule else ""))

    btctl = shutil.which("bluetoothctl")
    check("PASS" if btctl else "FAIL", "bluetoothctl (BlueZ)", btctl or "missing", "sudo apt install bluez")
    if not btctl:
        return None
    code, out = run([btctl, "show"], 6)
    if code != 0 or "Controller" not in out:
        check("FAIL", "Bluetooth controller", (out.strip().splitlines() or ["none"])[-1][:100],
              "sudo systemctl enable --now bluetooth; rfkill unblock bluetooth; is there an adapter? (bluetoothctl list)")
        return None
    powered = "Powered: yes" in out
    check("PASS" if powered else "WARN", "Bluetooth controller", "powered" if powered else "off",
          "bluetoothctl power on")

    mac = cl.find_chair_mac(paired_only=True)
    info = cl.bluetoothctl_info(mac) if mac else {}
    if mac and info.get("Paired") == "yes":
        check("PASS", f"{cl.CHAIR_NAME} paired", f"{mac} trusted={info.get('Trusted', '?')}")
        if info.get("Connected") == "yes":
            check("WARN", f"{cl.CHAIR_NAME} connection", "BlueZ shows it connected (a tap, or a stray `connect`)",
                  f"if no tap is running: bluetoothctl disconnect {mac}")
        return mac
    seen = cl.find_chair_mac()
    check("FAIL", f"{cl.CHAIR_NAME} paired", f"seen as {seen}, not paired" if seen else "not paired",
          "chair battery on, then: bash tools/bt_pair.sh")
    return None


def tap_running(port=8766):
    try:
        socket.create_connection(("127.0.0.1", port), timeout=1).close()
        return True
    except OSError:
        return False


def tap_status():
    current = os.path.join(ROOT, "logs", "live", "current.csv")
    if not tap_running():
        print(f"info  tap: not running (start: {PY} tools/chair_tap.py, see docs/LINUX.md)")
        return
    try:
        age = time.time() - os.path.getmtime(current)
        print(f"info  tap: running, logs/live/current.csv written {age:.0f} s ago")
    except OSError:
        print("info  tap: bridge up on 8766, no logs/live/current.csv yet")


def bt_link_check(mac):
    if tap_running():
        current = os.path.join(ROOT, "logs", "live", "current.csv")
        try:
            age = time.time() - os.path.getmtime(current)
        except OSError:
            age = 1e9
        check("PASS" if age < 10 else "FAIL", "Bluetooth link (via the running tap)",
              f"current.csv {age:.0f} s old" if age < 1e8 else "no current.csv",
              "chair battery on and in range; the tap reconnects by itself (see logs/live/tap.out)")
        return
    if sys.platform == "darwin":
        try:
            import serial
            port = cl.mac_chair_port()
            with serial.Serial(port, 115200, timeout=1) as link:
                end = time.monotonic() + 8
                while time.monotonic() < end:
                    line = link.readline(4096)
                    if line.startswith(b"DBG ") and line.endswith(b"\n"):
                        check("PASS", "Chair telemetry", port)
                        return
            raise OSError(f"No DBG telemetry on {port} in 8 seconds")
        except (OSError, ImportError) as exc:
            check("FAIL", "Chair telemetry", str(exc), "Check pairing, power and other open clients")
        return
    mac = mac or cl.chair_mac()
    try:
        sock = cl.open_rfcomm(mac, timeout=20)
    except OSError as e:
        check("FAIL", "Bluetooth link (RFCOMM)", str(e), "chair battery on, paired (bash tools/bt_pair.sh), nothing else connected")
        return
    got, end = b"", time.time() + 8
    sock.settimeout(1)
    try:
        while time.time() < end and got.count(b"\n") < 5:
            try:
                got += sock.recv(4096)
            except socket.timeout:
                pass
    finally:
        sock.close()
    lines = got.count(b"\n")
    check("PASS" if lines else "FAIL", "Bluetooth link (RFCOMM)",
          f"{mac}: {lines} telemetry lines in {8 - max(0, end - time.time()):.0f} s" if lines else f"{mac}: connected, no data",
          "chair battery on? The firmware streams telemetry whenever it runs")


def main():
    ap = argparse.ArgumentParser(description="Check this laptop is ready to build, flash and tune the chair.")
    ap.add_argument("--build", action="store_true", help="also run `pio run` (minutes the first time)")
    ap.add_argument("--tests", action="store_true", help="also run the native and tools tests")
    ap.add_argument("--usb", action="store_true", help="a Teensy on USB is required")
    ap.add_argument("--bt", action="store_true", help="open the Bluetooth link and wait for telemetry (chair on)")
    a = ap.parse_args()

    where = "WSL" if cl.under_wsl() else sys.platform
    print(f"LEAN doctor: {where}, checkout {ROOT}\n")
    python_checks()
    pio_checks(a.build)
    test_checks(a.tests)
    if cl.under_wsl():
        check("WARN", "WSL", "no USB serial or Bluetooth from WSL; build and tests only",
              "flash and tap from native Linux or Windows")
    else:
        usb_checks(a.usb)
    mac = linux_checks() if cl.LINUX and not cl.under_wsl() else None
    if a.bt:
        bt_link_check(mac)
    tap_status()

    fails, warns = RESULTS.count("FAIL"), RESULTS.count("WARN")
    print(f"\n{'READY' if not fails else 'NOT READY'}: {RESULTS.count('PASS')} pass, {warns} warn, {fails} fail")
    return 1 if fails else 0


if __name__ == "__main__":
    sys.exit(main())
