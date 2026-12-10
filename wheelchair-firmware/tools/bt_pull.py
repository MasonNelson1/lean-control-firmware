r"""Pull the chair's ride log over Bluetooth: the SD card's record, without the card.

    python -X utf8 tools\bt_pull.py               # what is new since the last pull, through the tap's bridge
    python -X utf8 tools\bt_pull.py --all         # everything the chair still holds
    python -X utf8 tools\bt_pull.py --port COM7   # straight to the HC-06's COM port (nothing else may hold it)
    python -X utf8 tools\bt_pull.py --dir D:\rides --no-decode

Chair in DISARM and standing still, battery on, no USB needed. The firmware
refuses otherwise and stops the moment that changes. By default it goes
through chair_tap.py's bridge (ws://127.0.0.1:8766: Pit Wall's "Connect
Bluetooth" starts the tap), so the live page keeps its link.

Ends on one line: `PULL OK: ...` or `PULL FAILED: why`. Exit code 0 only on success.

What it does (src/bt_log.h has the chair's side): with no SD card the chair keeps
the SD logger's 512-byte sectors in RAM (PSRAM if fitted: about half an hour;
else about two minutes), numbered 1, 2, 3, ... since power-on, oldest
overwritten. INFO says which numbers it holds; DUMP <from> <count> streams them
as `BTL <seq> <base64>` lines while the live telemetry pauses. Every sector
carries its own CRC-32 and number, so each one is checked, and whatever the
radio lost is asked for again until the range is complete (or the chair
overwrote it first: then a `BT GAP` note marks the place). The sectors go into
logs\sd\BT-<date>-<time>.BIN, the same format as an SD card file, and are
decoded into the same .csv and .tap.csv files sd_pull.py writes, so every tool
reads them unchanged.

Only what is new since the last pull of this power-on is fetched (state in
<dir>\bt_pull_state.json), so one press after each ride gives one file per ride.
"""

import argparse
import base64
import binascii
import datetime as dt
import json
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
import sd_decode  # noqa: E402

DEFAULT_DIR = os.path.join(ROOT, "logs", "sd")
STATE_NAME = "bt_pull_state.json"
SECTOR = sd_decode.SECTOR
CMD_INFO, CMD_DUMP, CMD_STOP = 0x50, 0x51, 0x52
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
                            "Pit Wall, or run tools\\chair_tap.py, or pass --port") from None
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
            raise PullError("the chair must be in DISARM and standing still (it stops a pull the moment it moves)")
        if result == 2:
            raise PullError("this chair keeps no RAM log (a card answered at power-on and there is no PSRAM): "
                            "use Pull SD")
        if result:
            raise PullError(f"the chair refused the dump (result {result})")
        return start, end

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


def build_bin(stamp, first, stop, got, note):
    """The .BIN: a header, a note sector, then sectors first..stop-1 numbered from 2
    (each sealed again with its place in this file), a BT GAP note for each run
    the chair overwrote before it could be fetched."""
    first_ms = last_ms(got[min(got)]) if got else 0
    out = [file_header(stamp), seal(text_record(first_ms, note), 1)]
    seq, ms = first, first_ms
    while seq < stop:
        if seq in got:
            out.append(seal(payload_of(got[seq]), len(out)))
            ms = last_ms(got[seq], ms)
            seq += 1
            continue
        end = seq
        while end < stop and end not in got:
            end += 1
        out.append(seal(text_record(ms, f"BT GAP sectors {seq}-{end - 1} ({end - seq} x 496 bytes) were overwritten "
                                        "on the chair before they could be pulled"), len(out)))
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


def fetch(chair, first, stop, progress=None):
    """Sectors first..stop-1 -> ({seq: sector}, {gone seqs}, re-asked count)."""
    got, gone, asked, idle, requested = {}, set(), 0, 0, set()
    started, shown = time.monotonic(), 0.0
    while True:
        missing = [s for s in range(first, stop) if s not in got and s not in gone]
        if not missing:
            return got, gone, asked
        start, count = requests(missing)
        asked += sum(1 for s in range(start, start + count) if s in requested)
        requested.update(range(start, start + count))
        before = len(got) + len(gone)
        chair.lines.clear()
        dstart, dend = chair.dump(start, count)
        heard, ended = time.monotonic(), False
        while not ended and time.monotonic() - heard < SILENCE:
            if chair.pump(0.2):
                heard = time.monotonic()
            for line in chair.lines:
                if line.startswith("BTL END "):
                    p = line.split()
                    ended = ended or (len(p) == 5 and p[2] == str(dstart) and p[4] != "replaced")
                elif line.startswith("BTL GONE "):
                    p = line.split()
                    if len(p) == 4 and p[2].isdigit() and p[3].isdigit():
                        gone.update(s for s in range(int(p[2]), int(p[3]) + 1) if first <= s < stop and s not in got)
                else:
                    checked = check_line(line)
                    if checked and first <= checked[0] < stop:
                        got[checked[0]] = checked[1]
                        gone.discard(checked[0])
            chair.lines.clear()
            if progress and time.monotonic() - shown > 2.0:
                shown = time.monotonic()
                progress(len(got), stop - first, len(got) * SECTOR / max(shown - started, 1e-3))
        if not ended:
            chair.stop()
        idle = 0 if len(got) + len(gone) > before else idle + 1
        if idle >= MAX_IDLE_ROUNDS:
            raise PullError(f"{len(missing)} sectors would not come through after {idle} tries in a row "
                            f"(first missing: {missing[0]})")


def load_state(directory):
    try:
        with open(os.path.join(directory, STATE_NAME), encoding="utf-8") as f:
            return json.load(f)
    except (OSError, ValueError):
        return None


def save_state(directory, info, nxt, crc):
    with open(os.path.join(directory, STATE_NAME), "w", encoding="utf-8") as f:
        json.dump(dict(stamp=info["stamp"], up_ms=info["now_ms"], next=nxt, crc=crc), f)


def resume_from(chair, info, state):
    """Where this pull starts: past the last pull if it was this power-on (the last
    sector it got is still on the chair with the same CRC, or already overwritten),
    else the oldest sector held."""
    if not state or state.get("stamp") != info["stamp"] or info["now_ms"] < state.get("up_ms", 0) \
            or not info["oldest"] <= state.get("next", 0) <= info["next"]:
        return info["oldest"]
    last = state["next"] - 1
    if last < info["oldest"]:
        return info["oldest"]
    got, _, _ = fetch(chair, last, last + 1)
    if last in got and struct.unpack_from("<I", got[last], SECTOR - 4)[0] == state.get("crc"):
        return state["next"]
    return info["oldest"]  # a different power-on that happened to reach as far


def pull(chair, directory, everything=False, decode=True, now=None):
    """Returns (path or None, summary text)."""
    os.makedirs(directory, exist_ok=True)
    chair.stop()  # a dump an interrupted pull may have left running
    info = chair.info()
    if info["store"] == "off":
        raise PullError("this chair keeps no RAM log (a card answered at power-on and there is no PSRAM): "
                        "use Pull SD")
    if not info["quiet"]:
        raise PullError("the chair must be in DISARM and standing still")
    say(f"  chair: build {info['stamp']:08x}, up {info['now_ms'] / 60000:.1f} min, store {info['store']} "
        f"({info['capacity']} sectors, {info['capacity'] * 496 / 4.0e3 / 60:.0f} min), holds "
        f"{info['oldest']}-{info['next'] - 1}" + (" (recording now)" if info["recording"] else "")
        + (f"; {info['oldest'] - 1} older sectors already overwritten" if info["oldest"] > 1 else ""))
    first = info["oldest"] if everything else resume_from(chair, info, load_state(directory))
    stop = info["next"]
    if first >= stop:
        return None, "nothing new since the last pull"
    started = time.monotonic()

    def progress(done, of, rate):
        say(f"  {done} of {of} sectors, {rate / 1e3:.1f} kB/s")

    got, gone, asked = fetch(chair, first, stop, progress)
    took = max(time.monotonic() - started, 1e-3)
    name = "BT-" + (now or dt.datetime.now()).strftime("%Y%m%d-%H%M%S") + ".BIN"
    path = os.path.join(directory, name)
    note = (f"BT PULL stamp={info['stamp']:08x} sectors={first}-{stop - 1} got={len(got)} gone={len(gone)} "
            f"reasked={asked} chair_oldest={info['oldest']} up_ms={info['now_ms']}")
    data = build_bin(info["stamp"], first, stop, got, note)
    with open(path + ".part", "wb") as f:
        f.write(data)
    try:
        log = sd_decode.read(path + ".part")
    except sd_decode.NotALog as e:
        raise PullError(f"{name}: {e}")
    if log.sectors != len(data) // SECTOR - 1:
        raise PullError(f"{name}: only {log.sectors} of {len(data) // SECTOR - 1} sectors decode ({log.end})")
    os.replace(path + ".part", path)
    if stop - 1 in got:
        save_state(directory, info, stop, struct.unpack_from("<I", got[stop - 1], SECTOR - 4)[0])
    kb = len(got) * SECTOR / 1e3
    say(f"  {name}: {len(got)} sectors ({kb:.0f} kB) in {took:.1f} s ({kb / took:.1f} kB/s), "
        f"{asked} re-asked" + (f", {len(gone)} OVERWRITTEN before they could be pulled" if gone else ""))
    say(f"    {sd_decode.summary(log)}")
    if decode:
        base = os.path.splitext(path)[0]
        sd_decode.write_csv(log, base + ".csv")
        sd_decode.write_tap(log, base + ".tap.csv", name)
    return path, f"{name}, {len(got)} sectors, {kb:.0f} kB in {took:.0f} s ({kb / took:.1f} kB/s)" + \
        (f", {len(gone)} lost to overwrite" if gone else "")


def main(argv=None):
    ap = argparse.ArgumentParser(description="Pull the chair's ride log over Bluetooth (no SD card, no USB).")
    ap.add_argument("--port", help="the HC-06's COM port, straight (default: through the tap's bridge)")
    ap.add_argument("--bridge-port", type=int, default=8766)
    ap.add_argument("--dir", default=DEFAULT_DIR, help="where the log goes (default: logs\\sd)")
    ap.add_argument("--all", action="store_true", help="everything the chair holds, not only what is new")
    ap.add_argument("--no-decode", action="store_true", help="keep only the .BIN (no .csv / .tap.csv)")
    a = ap.parse_args(argv)
    transport = None
    try:
        transport = SerialTransport(a.port) if a.port else WsTransport(port=a.bridge_port)
        chair = Chair(transport)
        path, text = pull(chair, a.dir, a.all, not a.no_decode)
        say(f"PULL OK: {text}" + (f" in {os.path.normpath(a.dir)}" if path else ""))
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
