r"""Pull the chair's SD card ride logs over the USB cable.

    python -X utf8 tools\sd_pull.py                 # every log not yet in logs\sd\, then decode them
    python -X utf8 tools\sd_pull.py --list          # only show what is on the card
    python -X utf8 tools\sd_pull.py --delete        # ...and delete each from the card once it is safely here
    python -X utf8 tools\sd_pull.py --port COM3 --dir D:\rides --all --no-decode
    python3 tools/sd_pull.py --port /dev/ttyACM0  # Linux (found by itself when left out)

USB cable in, chair in DISARM and standing still (battery on or off): the
firmware refuses otherwise, and gives up a transfer the moment that changes.
Nothing else may have the Teensy's USB port open (a serial monitor, the
dashboard's wired mode).

Ends on one line: `PULL OK: n files, x MB` or `PULL FAILED: why`. Exit code 0
only on success.

How it talks to the chair (src/sd_log.h, src/sd_store.cpp): text commands on
the USB serial port, `SD LS`, `SD GET <name> [offset]`, `SD RM <name>`,
`SD STOP`. Replies are lines starting with "SD " among the ordinary telemetry
lines; file data comes as `SD DATA <offset> <length> <crc32>` followed by that
many raw bytes. Every chunk's CRC is checked, then the whole transfer's, then
every sector of the file on disk (each carries its own CRC). A bad or missing
chunk is asked for again from where it went wrong.

A file is written as NAME.part and renamed when it is complete and checked.
This boot's file (still being written on the chair) is fetched every time, as
far as it has got, and is never deleted: it can go after the next power-on.
"""

import argparse
import os
import re
import sys
import time
import zlib

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)
sys.path.insert(0, HERE)
import sd_decode  # noqa: E402

DEFAULT_DIR = os.path.join(ROOT, "logs", "sd")
TEENSY_VID = "16C0"
REPLY_TIMEOUT = 5.0   # seconds without the reply we are waiting for
RETRIES = 5           # per file: a damaged chunk, a stall

FILE_LINE = re.compile(rb"^SD FILE (LEAN\d{4,7}\.BIN) (\d+) ([01])$")
DATA_LINE = re.compile(rb"^SD DATA (\d+) (\d+) ([0-9a-f]{8})$")


class PullError(Exception):
    pass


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


class Chair:
    """The command/reply protocol over anything with read(n) and write(bytes).
    read() may return fewer bytes than asked, or none (a timeout)."""

    def __init__(self, link, timeout=REPLY_TIMEOUT):
        self.link = link
        self.timeout = timeout
        self.buf = b""

    def _fill(self, deadline):
        if time.monotonic() > deadline:
            raise PullError("the chair stopped answering (is the USB cable in, and nothing else using the port?)")
        self.buf += self.link.read(4096) or b""

    def _line(self, deadline):
        while b"\n" not in self.buf:
            self._fill(deadline)
        line, self.buf = self.buf.split(b"\n", 1)
        return line.rstrip(b"\r")

    def _exact(self, n, deadline):
        while len(self.buf) < n:
            self._fill(deadline)
        data, self.buf = self.buf[:n], self.buf[n:]
        return data

    def _reply(self, deadline):
        """The next line that starts with "SD ": everything else is telemetry."""
        while True:
            line = self._line(deadline)
            if line.startswith(b"SD "):
                return line

    def _send(self, command):
        # The leading newline ends whatever half line the chair's parser may hold.
        self.link.write(b"\n" + command.encode("ascii") + b"\n")

    @staticmethod
    def _refused(line):
        why = line.decode("ascii", "replace")
        hints = {"not-disarmed-and-stopped": "the chair must be in DISARM and standing still",
                 "no-card": "the chair finds no SD card (it keeps trying: wait a minute, or power-cycle)",
                 "bad-format": "the card is not FAT32/exFAT formatted",
                 "starting": "the chair is still mounting the card: try again in a few seconds",
                 "write-error": "the card failed and is being mounted again: try again in a minute",
                 "stalled": "the card stopped answering and is being mounted again: try again in a minute",
                 "hung": "the card stopped answering and is being mounted again: try again in a minute",
                 "card": "the chair's card thread did not answer",
                 "off": "SD logging is switched off in this firmware (SD_LOG_ENABLED)",
                 "aborted": "the chair left DISARM or started to roll",
                 "busy": "another transfer is still running"}
        for key, hint in hints.items():
            if f"why={key}" in why:
                return PullError(f"{why} ({hint})")
        return PullError(why)

    def stop(self):
        """Give up whatever the chair is sending, and wait for it to say so."""
        self._send("SD STOP")
        deadline = time.monotonic() + self.timeout
        try:
            while self._reply(deadline) != b"SD STOP OK":
                pass
        except PullError:
            pass
        self.buf = b""

    def list(self):
        """[(name, bytes, is this boot's file)], in name order."""
        self._send("SD LS")
        deadline = time.monotonic() + self.timeout
        files = []
        while True:
            line = self._reply(deadline)
            m = FILE_LINE.match(line)
            if m:
                files.append((m[1].decode(), int(m[2]), m[3] == b"1"))
                deadline = time.monotonic() + self.timeout
            elif line.startswith(b"SD LS OK"):
                return sorted(files, key=lambda f: int(re.sub(r"\D", "", f[0])))
            elif line.startswith(b"SD ERR"):
                raise self._refused(line)

    def _get_from(self, name, offset, sink, progress):
        """One SD GET from `offset`. Returns the file's size. Raises _Resume(offset)
        when a chunk was damaged or out of place: everything before it is in sink."""
        self._send(f"SD GET {name} {offset}")
        deadline = time.monotonic() + self.timeout
        while True:
            line = self._reply(deadline)
            if line.startswith(b"SD ERR"):
                raise self._refused(line)
            m = re.match(rb"^SD GET OK (\S+) (\d+) (\d+)$", line)
            if m and m[1].decode() == name and int(m[3]) == offset:
                size = int(m[2])
                break
        crc = 0
        while True:
            deadline = time.monotonic() + self.timeout
            line = self._reply(deadline)
            m = DATA_LINE.match(line)
            if m:
                at, length, want = int(m[1]), int(m[2]), int(m[3], 16)
                if at != offset or length > 65536:
                    raise _Resume(offset)
                data = self._exact(length, deadline)
                if zlib.crc32(data) != want:
                    raise _Resume(offset)
                sink.write(data)
                crc = zlib.crc32(data, crc)
                offset += length
                progress(offset, size)
            elif line.startswith(b"SD END "):
                parts = line.split()
                if len(parts) != 5 or int(parts[3]) != size or offset != size or int(parts[4], 16) != crc:
                    raise _Resume(offset)
                return size
            elif line.startswith(b"SD ERR"):
                raise self._refused(line)
            elif line.startswith(b"SD DATA"):
                raise _Resume(offset)  # a header that does not parse: damaged

    def get(self, name, sink, progress=lambda done, size: None):
        """Fetch a whole file into sink (a binary file object). Returns its size."""
        offset = 0
        for _ in range(RETRIES + 1):
            try:
                return self._get_from(name, offset, sink, progress)
            except _Resume as r:
                offset = r.offset - r.offset % sd_decode.SECTOR  # the chair takes whole sectors
                sink.seek(offset)
                sink.truncate()
                self.stop()
        raise PullError(f"{name}: the transfer kept failing at byte {offset}")

    def remove(self, name):
        self._send(f"SD RM {name}")
        deadline = time.monotonic() + self.timeout
        while True:
            line = self._reply(deadline)
            if line == f"SD RM OK {name}".encode():
                return
            if line.startswith(b"SD ERR"):
                raise self._refused(line)


class _Resume(Exception):
    def __init__(self, offset):
        self.offset = offset


def check_file(path, size):
    """The file on disk: the right length, a valid header, and every sector this
    file's own (each has a CRC). Returns the decoded log."""
    if os.path.getsize(path) != size:
        raise PullError(f"{os.path.basename(path)}: {os.path.getsize(path)} bytes on disk, the chair said {size}")
    try:
        log = sd_decode.read(path)
    except sd_decode.NotALog as e:
        raise PullError(f"{os.path.basename(path)}: {e}")
    if log.sectors != size // sd_decode.SECTOR - 1:
        raise PullError(f"{os.path.basename(path)}: only {log.sectors} of {size // sd_decode.SECTOR - 1} sectors "
                        f"are good ({log.end})")
    return log


def pull(chair, directory, delete=False, everything=False, decode=True, only=None):
    """Returns (files fetched, bytes fetched, files already here)."""
    files = chair.list()
    if only:
        files = [f for f in files if f[0] in only]
    os.makedirs(directory, exist_ok=True)
    fetched = total = skipped = 0
    for name, size, current in files:
        path = os.path.join(directory, name)
        have = os.path.exists(path) and os.path.getsize(path) == size
        if size < sd_decode.SECTOR:
            say(f"  {name}: empty on the card (the power went as it was created), skipped")
            continue
        if have and not everything and not current:
            skipped += 1
            if delete:
                check_file(path, size)
                chair.remove(name)
                say(f"  {name}: already here and checked; deleted from the card")
            continue
        part = path + ".part"
        started = time.monotonic()
        shown = [0.0]

        def progress(done, of, name=name):
            if time.monotonic() - shown[0] > 2.0:
                shown[0] = time.monotonic()
                say(f"  {name}: {done / 1e6:.1f} of {of / 1e6:.1f} MB")

        with open(part, "w+b") as f:
            got = chair.get(name, f, progress)
        log = check_file(part, got)
        os.replace(part, path)
        took = max(time.monotonic() - started, 1e-3)
        fetched += 1
        total += got
        say(f"  {name}: {got / 1e6:.2f} MB in {took:.1f} s ({got / 1e6 / took:.2f} MB/s), checked"
            + (" (this boot's file, still growing on the chair)" if current else ""))
        say(f"    {sd_decode.summary(log)}")
        if decode:
            base = os.path.splitext(path)[0]
            sd_decode.write_csv(log, base + ".csv")
            sd_decode.write_tap(log, base + ".tap.csv", name)
        if delete and not current:
            chair.remove(name)
            say(f"    deleted from the card")
    return fetched, total, skipped


def main(argv=None):
    ap = argparse.ArgumentParser(description="Pull the chair's SD card ride logs over USB.")
    ap.add_argument("--port", help="the Teensy's USB serial port (default: found by USB vendor id 16C0)")
    ap.add_argument("--dir", default=DEFAULT_DIR, help="where the logs go (default: logs\\sd)")
    ap.add_argument("--list", action="store_true", help="show the card's files and stop")
    ap.add_argument("--all", action="store_true", help="fetch files that are already here too")
    ap.add_argument("--delete", action="store_true", help="delete each file from the card once it is here and checked")
    ap.add_argument("--no-decode", action="store_true", help="keep only the .BIN (no .csv / .tap.csv)")
    ap.add_argument("files", nargs="*", help="only these (e.g. LEAN0007.BIN)")
    a = ap.parse_args(argv)
    try:
        import serial
    except ImportError:
        say("PULL FAILED: pyserial is not installed for this Python (pip install pyserial).")
        return 2
    port = a.port or teensy_port()
    if not port:
        say("PULL FAILED: no Teensy on USB. Plug the cable in.")
        return 2
    try:
        link = serial.Serial(port, 115200, timeout=0.2)
    except Exception as e:
        say(f"PULL FAILED: could not open {port} ({e}). Is a serial monitor or the dashboard using it?")
        return 2
    try:
        chair = Chair(link)
        chair.stop()  # a transfer an earlier, interrupted pull may have left running
        if a.list:
            files = chair.list()
            for name, size, current in files:
                say(f"  {name}  {size / 1e6:8.2f} MB" + ("  (this boot's, still being written)" if current else ""))
            say(f"PULL OK: {len(files)} files on the card, {sum(f[1] for f in files) / 1e6:.1f} MB (nothing fetched)")
            return 0
        fetched, total, skipped = pull(chair, a.dir, a.delete, a.all, not a.no_decode, set(a.files) or None)
        say(f"PULL OK: {fetched} files, {total / 1e6:.1f} MB" + (f" ({skipped} already here)" if skipped else "")
            + f" in {os.path.normpath(a.dir)}")
        return 0
    except PullError as e:
        say(f"PULL FAILED: {e}")
        return 1
    except Exception as e:  # a pulled cable shows up as a serial exception
        say(f"PULL FAILED: {type(e).__name__}: {e}")
        return 1
    finally:
        try:
            link.close()
        except Exception:
            pass


if __name__ == "__main__":
    sys.exit(main())
