"""Finding the chair from any laptop: its HC-06 over Bluetooth, its Teensy on USB.

Stdlib only, so every tool (and doctor.py) can import it before pyserial is
installed. Windows keeps working as before; the Linux paths use bluetoothctl
(BlueZ) and /sys.

    python3 tools/chair_link.py      # prints what it finds: chair MAC, Teensy on USB
"""

import glob
import os
import re
import shutil
import socket
import subprocess
import sys

CHAIR_NAME = "LEANReciever"       # the HC-06's name (spelled as the module has it)
CHAIR_MAC = "98:DA:60:0A:41:3C"   # this chair's HC-06: the fallback when nothing can be discovered
CHAIR_PIN = "8976"
RFCOMM_CHANNEL = 1                # the HC-06's only SPP channel
TEENSY_VID = "16c0"               # PJRC; serial mode and bootloader (HalfKay) both use it

WINDOWS = os.name == "nt"
LINUX = sys.platform.startswith("linux")
MAC_RE = re.compile(r"\b([0-9A-Fa-f]{2}(?::[0-9A-Fa-f]{2}){5})\b")


def mac_chair_port():
    """Only auto-select the named receiver, never a generic Bluetooth or USB port."""
    matches = [path for path in glob.glob("/dev/cu.*")
               if re.fullmatch(r"/dev/cu\." + re.escape(CHAIR_NAME) + r"(?:[-.].+)?", path, re.I)]
    if len(matches) == 1:
        return matches[0]
    if matches:
        raise OSError(f"Multiple chair ports {matches}. Select one with chair_tap.py --port.")
    raise OSError(f"No serial port for {CHAIR_NAME}. Pair in System Settings > Bluetooth "
                  f"(PIN {CHAIR_PIN}), then check /dev/cu.*.")


def under_wsl():
    try:
        with open("/proc/version") as f:
            return "microsoft" in f.read().lower()
    except OSError:
        return False


def has_rfcomm():
    """True if this Python can open a Bluetooth RFCOMM socket. Distro Pythons
    (/usr/bin/python3) can; uv's and pyenv's downloaded Pythons usually can't
    (built without BlueZ headers)."""
    return hasattr(socket, "AF_BLUETOOTH") and hasattr(socket, "BTPROTO_RFCOMM")


def bluetoothctl_devices(paired_only=False, timeout=8):
    """[(mac, name)] from BlueZ's bluetoothctl, [] when it is missing or fails.
    BlueZ >= 5.65 says `devices Paired`; older ones `paired-devices`."""
    exe = shutil.which("bluetoothctl")
    if not exe:
        return []
    commands = [["devices", "Paired"], ["paired-devices"]] if paired_only else [["devices"]]
    for cmd in commands:
        try:
            out = subprocess.run([exe, *cmd], capture_output=True, text=True, timeout=timeout,
                                 stdin=subprocess.DEVNULL).stdout
        except (OSError, subprocess.SubprocessError):
            return []  # bluetoothd not running (bluetoothctl waits for it forever) or no permission
        found = []
        for line in out.splitlines():
            m = re.match(r"\s*Device\s+([0-9A-Fa-f:]{17})\s+(.*\S)?\s*$", line)
            if m:
                found.append((m.group(1).upper(), (m.group(2) or "").strip()))
        if found or "Invalid command" not in out:
            return found
    return []


def bluetoothctl_info(mac, timeout=8):
    """{'Paired': 'yes', 'Trusted': 'yes', 'Name': ...} for one device, {} if unknown."""
    exe = shutil.which("bluetoothctl")
    if not exe:
        return {}
    try:
        out = subprocess.run([exe, "info", mac], capture_output=True, text=True, timeout=timeout,
                             stdin=subprocess.DEVNULL).stdout
    except (OSError, subprocess.SubprocessError):
        return {}
    info = {}
    for line in out.splitlines():
        key, sep, value = line.strip().partition(": ")
        if sep and key and key not in info:
            info[key] = value.strip()
    return info


def find_chair_mac(name=CHAIR_NAME, paired_only=False):
    """The HC-06's MAC by name: paired devices first, then any BlueZ knows of.
    None when bluetoothctl is missing (Windows) or has never seen it."""
    lists = [bluetoothctl_devices(True)] + ([] if paired_only else [bluetoothctl_devices(False)])
    for devices in lists:
        macs = [mac for mac, dev_name in devices if dev_name.lower() == name.lower()]
        if len(macs) > 1:
            # The module can also advertise a BLE entry with its own address, which has no
            # serial channel. Prefer the known classic MAC, then any entry with a classic Class.
            if CHAIR_MAC in macs:
                return CHAIR_MAC
            macs.sort(key=lambda m: "Class" not in bluetoothctl_info(m))
        if macs:
            return macs[0]
    return None


def chair_mac(explicit=None):
    """--bt's value: an explicit MAC wins, else discover by name, else the known chair."""
    if explicit:
        if not MAC_RE.fullmatch(explicit):
            raise SystemExit(f"--bt wants a MAC like {CHAIR_MAC}, not {explicit!r}")
        return explicit.upper()
    return find_chair_mac() or CHAIR_MAC


def open_rfcomm(mac, timeout=15):
    """A connected RFCOMM socket to the HC-06. Raises OSError with a readable message."""
    if not has_rfcomm():
        raise OSError(f"this Python ({sys.executable}) has no Bluetooth RFCOMM support. "
                      "On Linux use the distro Python (/usr/bin/python3, or the .venv linux_setup.sh makes from it), "
                      "or bind a port: sudo rfcomm bind 0 " + mac + " 1  then pass --port /dev/rfcomm0")
    sock = socket.socket(socket.AF_BLUETOOTH, socket.SOCK_STREAM, socket.BTPROTO_RFCOMM)
    sock.settimeout(timeout)
    try:
        sock.connect((mac, RFCOMM_CHANNEL))
    except OSError as e:
        sock.close()
        hint = ""
        if getattr(e, "errno", None) in (16, 111, 112, 113, 115, 116):  # busy, refused, host down/unreachable, timed out
            hint = (" (chair off, out of range, or something else holds the HC-06: it takes one connection; "
                    "is chair_tap.py already running?)")
        elif getattr(e, "errno", None) in (13, 1):
            hint = f" (not paired? pair it once: bash tools/bt_pair.sh  [PIN {CHAIR_PIN}])"
        raise OSError(f"RFCOMM connect to {mac}: {e}{hint}") from None
    return sock


def teensy_usb_linux():
    """Teensys on USB per /sys (works in serial mode and in the bootloader,
    and needs no permissions). [(sysfs name, product id, product string)]."""
    found = []
    for vid_file in glob.glob("/sys/bus/usb/devices/*/idVendor"):
        d = os.path.dirname(vid_file)
        try:
            if open(vid_file).read().strip().lower() != TEENSY_VID:
                continue
            pid = open(os.path.join(d, "idProduct")).read().strip().lower()
        except OSError:
            continue
        try:
            product = open(os.path.join(d, "product")).read().strip()
        except OSError:
            product = ""
        found.append((os.path.basename(d), pid, product))
    return found


def teensy_serial_port():
    """The Teensy's USB serial port (COMx, /dev/ttyACMx) by vendor id, or None."""
    try:
        from serial.tools import list_ports
    except ImportError:
        return None
    for p in list_ports.comports():
        if TEENSY_VID.upper() in (p.hwid or "").upper():
            return p.device
    return None


def teensy_plugged():
    """True if a Teensy is on USB, as a serial port or in its bootloader."""
    if teensy_serial_port():
        return True
    if LINUX and not under_wsl():
        return bool(teensy_usb_linux())
    if WINDOWS or under_wsl():
        ps = "powershell.exe" if under_wsl() else "powershell"
        try:
            out = subprocess.run(
                [ps, "-NoProfile", "-Command",
                 "(Get-PnpDevice -PresentOnly -ErrorAction SilentlyContinue | "
                 "Where-Object { $_.InstanceId -match 'VID_16C0' } | Measure-Object).Count"],
                capture_output=True, text=True, timeout=20, stdin=subprocess.DEVNULL).stdout.strip()
            return out.isdigit() and int(out) > 0
        except (OSError, subprocess.SubprocessError):
            return False
    return False


def find_pio():
    """PlatformIO's pio: PATH, then the usual install places (installer penv,
    uv/pipx's ~/.local/bin, Windows' .exe). Falls back to plain "pio"."""
    found = shutil.which("pio") or shutil.which("platformio")
    if found:
        return found
    home = os.path.expanduser("~")
    guesses = [os.path.join(home, ".local", "bin", "pio.exe"),
               os.path.join(home, ".platformio", "penv", "Scripts", "pio.exe")] if WINDOWS else \
              [os.path.join(home, ".platformio", "penv", "bin", "pio"),
               os.path.join(home, ".local", "bin", "pio")]
    for g in guesses:
        if os.path.isfile(g) and os.access(g, os.X_OK):
            return g
    return "pio"


def main():
    print(f"python: {sys.executable} ({sys.version.split()[0]}), RFCOMM sockets: {'yes' if has_rfcomm() else 'no'}")
    mac = find_chair_mac()
    if mac:
        info = bluetoothctl_info(mac)
        print(f"chair HC-06: {mac}  paired={info.get('Paired', '?')} trusted={info.get('Trusted', '?')}")
    else:
        print(f"chair HC-06: not found by name {CHAIR_NAME!r} (bluetoothctl {'present' if shutil.which('bluetoothctl') else 'missing'}); "
              f"tools fall back to {CHAIR_MAC}")
    print(f"Teensy on USB: {'yes' if teensy_plugged() else 'no'}  serial port: {teensy_serial_port() or '-'}")
    print(f"pio: {find_pio()}")


if __name__ == "__main__":
    main()
