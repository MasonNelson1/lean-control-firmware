r"""Pull the chair's ride log over Bluetooth: the SD card's record, without the card.

    python -X utf8 tools\bt_pull.py --window 412000:427000 --window 480000:495000
                                                  # stretches of chair time (millis): what Pit Wall's
                                                  # "Pull ride (BT)" asks for around each mark, note and Send
    python -X utf8 tools\bt_pull.py               # the last 30 s (--last N for another length)
    python -X utf8 tools\bt_pull.py --all         # everything the chair still holds (minutes over the radio)
    python -X utf8 tools\bt_pull.py --port COM7   # straight to the HC-06's COM port (nothing else may hold it)
    python3 tools/bt_pull.py --bt                 # Linux, tap NOT running: straight RFCOMM to "LEANReciever"
    python3 tools/bt_pull.py --port /dev/rfcomm0  # Linux, a bound rfcomm port (tap not running)

Chair in DISARM, battery on, no USB needed (the wheels may be pushed). The
firmware refuses otherwise and stops the moment it leaves DISARM. By default it
goes through chair_tap.py's bridge (ws://127.0.0.1:8766: Pit Wall's "Connect
Bluetooth" starts the tap), so the live page keeps its link.

Ends on one line: `PULL OK: ...`, `PULL PARTIAL: ...` (exit 3: a file with what
did arrive, BT GAP notes where sectors are missing) or `PULL FAILED: why` (exit 1).

What it does (src/bt_log.h has the chair's side): with no SD card the chair keeps
the SD logger's 512-byte sectors in RAM (PSRAM if fitted: about half an hour;
else about two minutes), numbered 1, 2, 3, ... since power-on, oldest
overwritten. FIND <ms> says which sector holds a chair time; DUMP <from>
<count> streams sectors as `BTL <seq> <base64>` lines while the live telemetry
pauses. Every sector carries its own CRC-32 and number, so each one is checked,
and whatever the radio lost (about a quarter of the lines on 2026-12-09) is
asked for again until the windows are complete, or the chair overwrote it first.
The sectors go into logs\sd\BT-<date>-<time>.BIN, the SD card file format, with
BT WINDOW / BT SKIP / BT GAP notes as text lines, and are decoded into the same
.csv and .tap.csv files sd_pull.py writes, so every tool reads them unchanged.
"""

import argparse
import base64
import binascii
import datetime as dt
import os
import random
import select
import socket
import struct
import sys
import time
import zlib

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)
sys.path.insert(0, HERE)
import chair_config as cc  # noqa: E402
import chair_link  # noqa: E402
import sd_decode  # noqa: E402

DEFAULT_DIR = os.path.join(ROOT, "logs", "sd")
SECTOR = sd_decode.SECTOR
CMD_INFO, CMD_DUMP, CMD_STOP, CMD_FIND = 0x50, 0x51, 0x52, 0x53
STORES = {0: "off", 1: "ram", 2: "psram"}
RAM_FILE = 0          # btlog::RamFileNumber
CHUNK = 256           # btlog::DumpMax
MERGE_GAP = 4         # re-send up to this many good sectors rather than pay another round trip
SILENCE = 3.0         # seconds without a line: the dump is given up and asked for again
MAX_IDLE_ROUNDS = 8   # rounds in a row that bring nothing new


class PullError(Exception):
    pass


def say(text):
    print(time.strftime("%H:%M:%S"), text, flush=True)


# ---------------------------------------------------------------- transports
class WsTransport:
    """The tap's bridge: a WebSocket that carries every byte both ways."""

    def __init__(self, host="127.0.0.1", port=8766, timeout=3.0):
        try:
            self.sock = socket.create_connection((host, port), timeout=timeout)
        except OSError as e:
            raise PullError(f"can't reach the tap's bridge at ws://{host}:{port} ({e}): press Connect Bluetooth in "
                            "Pit Wall, or run tools/chair_tap.py, or pass --bt / --port") from None
        key = base64.b64encode(os.urandom(16)).decode()
        self.sock.sendall((f"GET / HTTP/1.1\r\nHost: {host}:{port}\r\nUpgrade: websocket\r\nConnection: Upgrade\r\n"
                           f"Sec-WebSocket-Key: {key}\r\nSec-WebSocket-Version: 13\r\n\r\n").encode())
        head = b""
        while b"\r\n\r\n" not in head:
            chunk = self.sock.recv(4096)
            if not chunk:
                raise PullError("the bridge closed during the WebSocket handshake")
            head += chunk
        status, _, rest = head.partition(b"\r\n\r\n")
        if b" 101 " not in status.split(b"\r\n")[0] + b" ":
            raise PullError("the bridge refused the WebSocket upgrade")
        self.ws = cc.WsDecoder()
        self.pending = bytearray()
        self._feed(rest)

    def _feed(self, data):
        for op, payload in self.ws.feed(data):
            if op in (0x1, 0x2):
                self.pending += payload
            elif op == 0x9:
                self.sock.sendall(cc.ws_frame(payload, 0xA))
            elif op == 0x8:
                raise PullError("the bridge closed the connection")

    def send(self, data):
        self.sock.sendall(cc.ws_frame(data))

    def recv(self, timeout):
        if not self.pending:
            ready, _, _ = select.select([self.sock], [], [], max(timeout, 0))
            if ready:
                data = self.sock.recv(65536)
                if not data:
                    raise PullError("the bridge closed the connection")
                self._feed(data)
        out, self.pending = bytes(self.pending), bytearray()
        return out

    def close(self):
        try:
            self.sock.sendall(cc.ws_frame(b"", 0x8))
            self.sock.close()
        except OSError:
            pass


class SerialTransport:
    """A COM port straight to the HC-06 (or anything with pyserial's read/write)."""

    def __init__(self, port, baud=115200):
        try:
            import serial
        except ImportError:
            raise PullError("pyserial is not installed for this Python (pip install pyserial)") from None
        try:
            self.ser = serial.Serial(port, baud, timeout=0)
        except Exception as e:
            raise PullError(f"could not open {port} ({e}). Is the tap using it? Leave out --port to go through it.")

    def send(self, data):
        self.ser.write(data)

    def recv(self, timeout):
        deadline = time.monotonic() + timeout
        while True:
            data = self.ser.read(self.ser.in_waiting or 1)
            if data or time.monotonic() >= deadline:
                return data
            time.sleep(0.005)

    def close(self):
        self.ser.close()


class RfcommTransport:
    """Straight to the HC-06 over a Bluetooth RFCOMM socket (Linux; Windows Python too)."""

    def __init__(self, mac):
        try:
            self.sock = chair_link.open_rfcomm(mac)
        except OSError as e:
            raise PullError(f"{e}. If chair_tap.py is running, leave out --bt to go through it.") from None

    def send(self, data):
        self.sock.sendall(data)

    def recv(self, timeout):
        ready, _, _ = select.select([self.sock], [], [], max(timeout, 0))
        if not ready:
            return b""
        data = self.sock.recv(65536)
        if not data:
            raise PullError("the Bluetooth link closed")
        return data

    def close(self):
        try:
            self.sock.close()
        except OSError:
            pass


# ---------------------------------------------------------------- the byte stream
class Splitter:
    """Text lines and zero-delimited COBS reply frames on one stream (as
    chair_config.Receiver), except that a "frame" that grows past any real reply
    is given up at once: a lost zero must not swallow the sector lines after it."""

    FRAME_MAX = 402

    def __init__(self, on_line, on_frame, valid_frame):
        self.on_line, self.on_frame, self.valid_frame = on_line, on_frame, valid_frame
        self.line, self.frame, self.skip = bytearray(), None, False

    def push(self, data):
        for byte in data:
            if byte == 0:
                if self.frame is None:
                    self.frame, self.line = bytearray(), bytearray()
                elif self.frame and self.valid_frame(bytes(self.frame)):
                    self.on_frame(bytes(self.frame))
                    self.frame = None
                else:
                    self.frame = bytearray()  # this zero may open the next frame
            elif self.frame is not None:
                self.frame.append(byte)
                if len(self.frame) > self.FRAME_MAX:
                    self.frame, self.skip = None, True  # not a reply: text, from the next line on
            elif byte == 10:
                if not self.skip:
                    self.on_line(self.line.decode("ascii", "replace").rstrip("\r"))
                self.line, self.skip = bytearray(), False
            elif len(self.line) < 4096:
                self.line.append(byte)


class Chair:
    """The three ride-log commands over a transport, and the BTL lines that follow."""

    def __init__(self, transport, timeout=2.5):
        self.t, self.timeout = transport, timeout
        self.lines, self.replies = [], []
        self.rx = Splitter(self._line, self.replies.append, lambda f: cc.response_frame(f) is not None)
        self.seq = random.randrange(256)

    def _line(self, line):
        if line.startswith("BTL "):
            self.lines.append(line)

    def pump(self, timeout):
        data = self.t.recv(timeout)
        if data:
            self.rx.push(data)
        return bool(data)

    def request(self, command, body=b""):
        for _ in range(3):
            seq = self.seq
            self.seq = (self.seq + 1) & 0xFF
            self.replies.clear()
            self.t.send(cc.request_frame(seq, command, body))
            deadline = time.monotonic() + self.timeout
            while time.monotonic() < deadline:
                self.pump(min(0.1, deadline - time.monotonic()))
                for frame in self.replies:
                    r = cc.response_frame(frame)
                    if r and r["seq"] == seq and r["command"] == command:
                        if r["status"] == 3:
                            raise PullError("the chair does not know the ride-log commands: its firmware is older "
                                            "than this tool (flash a build with src/bt_log.h)")
                        if r["status"]:
                            raise PullError(f"the chair refused the request (status {r['status']})")
                        return r["body"].data
                self.replies.clear()
        raise PullError("no reply from the chair (is it on, and the Bluetooth link up?)")

    def info(self):
        b = self.request(CMD_INFO)
        if len(b) < 29 or b[0] != 1:
            raise PullError("the chair's INFO reply has a layout this tool does not know")
        stamp, now_ms, oldest, nxt, cap, dropped = struct.unpack_from("<6I", b, 5)
        return dict(store=STORES.get(b[1], str(b[1])), recording=bool(b[2]), dumping=bool(b[3]), quiet=bool(b[4]),
                    stamp=stamp, now_ms=now_ms, oldest=oldest, next=nxt, capacity=cap, dropped=dropped)

    def dump(self, first, count):
        b = self.request(CMD_DUMP, struct.pack("<IH", first, count))
        result, start, end, oldest, nxt = struct.unpack_from("<B4I", b)
        if result == 1:
            raise PullError("the chair must be in DISARM (it stops a pull the moment it leaves)")
        if result == 2:
            raise PullError("this chair keeps no RAM log (a card answered at power-on and there is no PSRAM): "
                            "use Pull SD")
        if result:
            raise PullError(f"the chair refused the dump (result {result})")
        return start, end

    def find(self, ms):
        """-> (seq holding chair time ms, its first ms, oldest, next, oldest's first ms, newest's first ms)"""
        b = self.request(CMD_FIND, struct.pack("<I", ms & 0xFFFFFFFF))
        if len(b) < 24:
            raise PullError("the chair's FIND reply is too short")
        return struct.unpack_from("<6I", b)

    def stop(self):
        try:
            self.request(CMD_STOP)
        except PullError:
            pass


# ---------------------------------------------------------------- sectors
def check_line(line):
    """'BTL <seq> <base64>' -> (seq, 512 bytes) if whole and checked, else None."""
    parts = line.split(" ")
    if len(parts) != 3 or not parts[1].isdigit():
        return None
    try:
        sector = base64.b64decode(parts[2], validate=True)
    except (binascii.Error, ValueError):
        return None
    seq = int(parts[1])
    if len(sector) != SECTOR:
        return None
    magic, used, number, index = struct.unpack_from("<HHII", sector)
    crc_ok = struct.unpack_from("<I", sector, SECTOR - 4)[0] == zlib.crc32(sector[:SECTOR - 4])
    if magic != sd_decode.SECTOR_MAGIC or number != RAM_FILE or index != seq or used > sd_decode.PAYLOAD_MAX \
            or not crc_ok:
        return None
    return seq, sector


def file_header(stamp, number=RAM_FILE):
    head = sd_decode.FILE_MAGIC + struct.pack("<HHIIIHH", sd_decode.FORMAT_VERSION, SECTOR, stamp, number, number, 0,
                                              sd_decode.SAMPLE.size)
    head = head.ljust(SECTOR - 4, b"\0")
    return head + struct.pack("<I", zlib.crc32(head))


def seal(payload, index, number=RAM_FILE):
    body = struct.pack("<HHII", sd_decode.SECTOR_MAGIC, len(payload), number, index) + \
        payload.ljust(sd_decode.PAYLOAD_MAX, b"\0")
    return body + struct.pack("<I", zlib.crc32(body))


def payload_of(sector):
    return sector[sd_decode.SECTOR_HEADER:sd_decode.SECTOR_HEADER + struct.unpack_from("<H", sector, 2)[0]]


def last_ms(sector, default=0):
    """The chair time of the last record in a sector (every record but DROP starts with one)."""
    p, at, ms = payload_of(sector), 0, default
    timed = (sd_decode.REC_SAMPLE, sd_decode.REC_TEXT, *(rec for rec, _, _ in sd_decode.EXTRA.values()))
    while at + 2 <= len(p) and p[at] != 0:
        kind, length = p[at], p[at + 1]
        if kind in timed and length >= 4 and at + 6 <= len(p):
            ms = struct.unpack_from("<I", p, at + 2)[0]
        at += 2 + length
    return ms


def text_record(ms, line):
    body = line.encode("utf-8")[:251]
    return bytes([sd_decode.REC_TEXT, 4 + len(body)]) + struct.pack("<I", ms) + body


def build_bin(stamp, ranges, got, notes):
    """The .BIN: a header, a note sector per line of `notes`, then each range's
    sectors (first..last inclusive) sealed again with their place in this file.
    A run inside a range that did not arrive gets a BT GAP note in its place;
    between ranges a BT SKIP note says what was left out on purpose."""
    first_ms = last_ms(got[min(got)]) if got else 0
    out = [file_header(stamp)]
    for note in notes:
        out.append(seal(text_record(first_ms, note), len(out)))
    ms = first_ms
    for n, (a, b) in enumerate(ranges):
        if n:
            out.append(seal(text_record(ms, f"BT SKIP sectors {ranges[n - 1][1] + 1}-{a - 1} not pulled (outside the "
                                            "marked windows)"), len(out)))
        seq = a
        while seq <= b:
            if seq in got:
                out.append(seal(payload_of(got[seq]), len(out)))
                ms = last_ms(got[seq], ms)
                seq += 1
                continue
            end = seq
            while end <= b and end not in got:
                end += 1
            out.append(seal(text_record(ms, f"BT GAP sectors {seq}-{end - 1} ({end - seq} x 496 bytes) did not "
                                            "arrive (overwritten on the chair first, or the pull was cut short)"),
                            len(out)))
            seq = end
    return b"".join(out)


# ---------------------------------------------------------------- the pull
def requests(missing, chunk=CHUNK, merge=MERGE_GAP):
    """Missing sequence numbers (sorted) -> the first (from, count) to ask for: a
    run, stretched over small holes, at most `chunk` long."""
    first = last = missing[0]
    for seq in missing[1:]:
        if seq - last > merge + 1 or seq - first >= chunk:
            break
        last = seq
    return first, last - first + 1


class Fetch:
    """Sectors of some ranges, asked for again until every one has come or the
    chair has overwritten it. `got` keeps whatever arrived, also when it fails."""

    def __init__(self, chair, ranges, progress=None):
        self.chair, self.progress = chair, progress
        self.wanted = sorted({s for a, b in ranges for s in range(a, b + 1)})
        self.got, self.gone, self.asked, self.requested = {}, set(), 0, set()

    def missing(self):
        return [s for s in self.wanted if s not in self.got and s not in self.gone]

    def run(self):
        started, shown, idle = time.monotonic(), 0.0, 0
        wanted = set(self.wanted)
        while True:
            missing = self.missing()
            if not missing:
                return
            start, count = requests(missing)
            self.asked += sum(1 for s in range(start, start + count) if s in self.requested)
            self.requested.update(range(start, start + count))
            before = len(self.got) + len(self.gone)
            self.chair.lines.clear()
            dstart, dend = self.chair.dump(start, count)
            # Ends on its END line; or when no BTL line has come for SILENCE (the END
            # itself can be clipped on the radio, and telemetry flows again after it:
            # 2026-12-09 a pull waited on that for a minute); or past the time the
            # whole dump should take.
            heard = time.monotonic()
            deadline = heard + SILENCE + 0.15 * max(dend - dstart, 1)
            ended = False
            while not ended and time.monotonic() - heard < SILENCE and time.monotonic() < deadline:
                self.chair.pump(0.1)
                for line in self.chair.lines:
                    heard = time.monotonic()
                    if line.startswith("BTL END "):
                        p = line.split()
                        ended = ended or (len(p) == 5 and p[2] == str(dstart) and p[4] != "replaced")
                    elif line.startswith("BTL GONE "):
                        p = line.split()
                        if len(p) == 4 and p[2].isdigit() and p[3].isdigit():
                            self.gone.update(s for s in range(int(p[2]), int(p[3]) + 1)
                                             if s in wanted and s not in self.got)
                    else:
                        checked = check_line(line)
                        if checked and checked[0] in wanted:
                            self.got[checked[0]] = checked[1]
                            self.gone.discard(checked[0])
                self.chair.lines.clear()
                if self.progress and time.monotonic() - shown > 2.0:
                    shown = time.monotonic()
                    self.progress(len(self.got), len(self.wanted),
                                  len(self.got) * SECTOR / max(shown - started, 1e-3))
            if not ended:
                self.chair.stop()
            idle = 0 if len(self.got) + len(self.gone) > before else idle + 1
            if idle >= MAX_IDLE_ROUNDS:
                raise PullError(f"{len(missing)} sectors would not come through after {idle} tries in a row "
                                f"(first missing: {missing[0]})")


def fetch(chair, first, stop, progress=None):
    """Sectors first..stop-1 -> ({seq: sector}, {gone seqs}, re-asked count)."""
    f = Fetch(chair, [(first, stop - 1)], progress)
    f.run()
    return f.got, f.gone, f.asked


def uptime(ms):
    return f"{ms // 60000}:{ms // 1000 % 60:02d}"


def plan(chair, info, windows):
    """Chair-time windows [(from_ms, to_ms)] -> merged sector ranges [(first, last)]
    and a line per window saying what it became."""
    ranges, said = [], []
    for a, b in sorted(windows):
        sa, _, oldest, nxt, oldest_ms, newest_ms = chair.find(max(a, 0))
        sb = chair.find(max(b, 0))[0]
        if nxt <= oldest or b < oldest_ms or a > info["now_ms"] + 1000:
            said.append(f"{uptime(a)}-{uptime(b)}: not on the chair (its RAM log holds {uptime(oldest_ms)}-"
                        f"{uptime(newest_ms)} up-time; older is overwritten, or it was another power-on)")
            continue
        clipped = " (its start is already overwritten)" if a < oldest_ms else ""
        ranges.append([sa, sb])
        said.append(f"{uptime(a)}-{uptime(b)}: sectors {sa}-{sb} ({sb - sa + 1}){clipped}")
    ranges.sort()
    merged = []
    for a, b in ranges:
        if merged and a <= merged[-1][1] + 1:
            merged[-1][1] = max(merged[-1][1], b)
        else:
            merged.append([a, b])
    return [tuple(r) for r in merged], said


def pull(chair, directory, windows=None, last_s=30.0, everything=False, decode=True, now=None):
    """Fetches the sectors of the chair-time windows (or the last `last_s`
    seconds, or everything), writes the .BIN, decodes it. Writes whatever
    arrived even when the pull fails half way. Returns (path or None, summary,
    complete)."""
    os.makedirs(directory, exist_ok=True)
    chair.stop()  # a dump an interrupted pull may have left running
    info = chair.info()
    if info["store"] == "off":
        raise PullError("this chair keeps no RAM log (a card answered at power-on and there is no PSRAM): "
                        "use Pull SD")
    if not info["quiet"]:
        raise PullError("the chair must be in DISARM")
    say(f"  chair: build {info['stamp']:08x}, up {uptime(info['now_ms'])}, store {info['store']} "
        f"({info['capacity']} sectors), holds {info['oldest']}-{info['next'] - 1}")
    if info["next"] <= info["oldest"]:
        return None, "the chair's RAM log is empty", True
    if everything:
        ranges, said = [(info["oldest"], info["next"] - 1)], ["everything held"]
    else:
        if not windows:
            windows = [(info["now_ms"] - int(last_s * 1000), info["now_ms"])]
        ranges, said = plan(chair, info, windows)
    for line in said:
        say("  window " + line)
    if not ranges:
        return None, "none of the windows is on the chair any more: " + "; ".join(said), False
    started = time.monotonic()

    def progress(done, of, rate):
        say(f"  {done} of {of} sectors, {rate / 1e3:.1f} kB/s")

    f = Fetch(chair, ranges, progress)
    why = ""
    try:
        f.run()
    except Exception as e:  # a dropped link, a stall: keep what came
        why = str(e) or type(e).__name__
        if not f.got:
            raise
    took = max(time.monotonic() - started, 1e-3)
    missing = len(f.wanted) - len(f.got)
    name = "BT-" + (now or dt.datetime.now()).strftime("%Y%m%d-%H%M%S") + ".BIN"
    path = os.path.join(directory, name)
    notes = [f"BT PULL stamp={info['stamp']:08x} up_ms={info['now_ms']} got={len(f.got)} of {len(f.wanted)} "
             f"reasked={f.asked}" + (f" CUT SHORT: {why}" if why else "")] + ["BT WINDOW " + w for w in said]
    data = build_bin(info["stamp"], ranges, f.got, notes)
    with open(path + ".part", "wb") as out:
        out.write(data)
    try:
        log = sd_decode.read(path + ".part")
    except sd_decode.NotALog as e:
        raise PullError(f"{name}: {e}")
    if log.sectors != len(data) // SECTOR - 1:
        raise PullError(f"{name}: only {log.sectors} of {len(data) // SECTOR - 1} sectors decode ({log.end})")
    os.replace(path + ".part", path)
    kb = len(f.got) * SECTOR / 1e3
    say(f"  {name}: {len(f.got)} of {len(f.wanted)} sectors ({kb:.0f} kB) in {took:.1f} s ({kb / took:.1f} kB/s), "
        f"{f.asked} re-asked" + (f", {missing} MISSING (BT GAP notes mark them)" if missing else ""))
    say(f"    {sd_decode.summary(log)}")
    if decode:
        base = os.path.splitext(path)[0]
        sd_decode.write_csv(log, base + ".csv")
        sd_decode.write_tap(log, base + ".tap.csv", name)
    text = (f"{name}: {'; '.join(said)}; {len(f.got)} sectors, {kb:.0f} kB in {took:.0f} s"
            + (f", {missing} missing" if missing else "") + (f" (cut short: {why})" if why else ""))
    return path, text, not why and not missing


def window_arg(text):
    a, _, b = text.partition(":")
    try:
        return int(a), int(b)
    except ValueError:
        raise argparse.ArgumentTypeError("a window is FROM_MS:TO_MS in chair time (millis)") from None


def main(argv=None):
    ap = argparse.ArgumentParser(description="Pull the chair's ride log over Bluetooth (no SD card, no USB).")
    ap.add_argument("--port", help="the HC-06's serial port (COM7, /dev/rfcomm0), straight "
                    "(default: through the tap's bridge)")
    ap.add_argument("--bt", nargs="?", const="auto", metavar="MAC",
                    help="straight RFCOMM to the HC-06, no tap (default MAC: the device named "
                         f"{chair_link.CHAIR_NAME} per bluetoothctl, else {chair_link.CHAIR_MAC})")
    ap.add_argument("--bridge-port", type=int, default=8766)
    ap.add_argument("--dir", default=DEFAULT_DIR, help="where the log goes (default: logs\\sd)")
    ap.add_argument("--window", type=window_arg, action="append", metavar="FROM_MS:TO_MS",
                    help="a stretch of chair time (millis, as Pit Wall's chair_ms) to fetch; repeat for more")
    ap.add_argument("--last", type=float, default=30.0, help="with no --window: the last this many seconds (30)")
    ap.add_argument("--all", action="store_true", help="everything the chair holds")
    ap.add_argument("--no-decode", action="store_true", help="keep only the .BIN (no .csv / .tap.csv)")
    a = ap.parse_args(argv)
    transport = None
    try:
        if a.bt:
            transport = RfcommTransport(chair_link.chair_mac(None if a.bt == "auto" else a.bt))
        elif a.port:
            transport = SerialTransport(a.port)
        else:
            transport = WsTransport(port=a.bridge_port)
        chair = Chair(transport)
        path, text, complete = pull(chair, a.dir, a.window, a.last, a.all, not a.no_decode)
        if path and not complete:
            say(f"PULL PARTIAL: {text}")
            return 3
        say(f"PULL OK: {text}")
        return 0
    except PullError as e:
        say(f"PULL FAILED: {e}")
        return 1
    except Exception as e:  # a dropped link shows up as a socket or serial error
        say(f"PULL FAILED: {type(e).__name__}: {e}")
        return 1
    finally:
        if transport:
            transport.close()


if __name__ == "__main__":
    sys.exit(main())
