"""The "chair drives, rider sits still" run: a short REMOTE script sent from the laptop
over the Bluetooth link the tap already owns. NEVER TRIED ON THE CHAIR.

How it reaches the wheels (firmware as of 2026-12-09, src/main.cpp + RemoteDriveMode):
  - The tap (tools/chair_tap.py) relays whatever a local WebSocket client sends on
    ws://127.0.0.1:8766 to the HC-06. The firmware's PacketSerial decodes COBS frames;
    a frame that is not a configuration request goes to RemoteDriveMode.
  - A drive frame is [0x01, int16 left, int16 right] (little-endian, -32767..32767 =
    -1..1), the same as the handset (controller-firmware sendDrive).
  - Only in REMOTE, which someone at the chair selects with the REMOTE button: the
    laptop cannot change the mode. In any other mode the frames are ignored.
  - With no frame for 100 ms (setting 40, "Controller timeout") the firmware sets both
    targets to zero, and the wheel smoother brings the chair to a stop.
  - The firmware shapes the frame: speed = mean, turn = half the difference, each
    through its response curve (settings 30 and 31: a power law with the exponent
    log(knee out)/log(knee in)), the turn scaled by the turn authority (0.45 standing
    to 0.25 at speed) and 0.75; wheels = 0.5 x MAX_SPEED x (speed +- turn); then the
    knob's speed cap and the same acceleration- and jerk-limited smoother as LEAN.

What this module adds, all on the laptop:
  - a script with hard limits (never above 2 m/s, 2 m/s^2, 1 rad/s; default 1.0 m/s,
    1.0 m/s^2, 0.5 rad/s; a Parker preset at half that), ramped so the chair itself
    never sees a step;
  - a dead man: the page must keep sending heartbeats (every 100 ms while a button or
    key is held); one missing for 200 ms and the sender goes silent, after which the
    firmware's own 100 ms timeout zeroes the wheels;
  - watchdogs on the chair's own data: the run stops if telemetry is older than 0.5 s,
    the mode is not REMOTE, or the measured speed or turn rate is 30% over the script;
  - it never starts by itself (the engine needs an unlock, then a hold, then a countdown).

What it cannot do without firmware changes (docs/AUTO-TUNE-ROUTINE.md has the list):
the link-loss stop is the firmware's own (up to MAX_ACCEL, about 3.7 m/s^2, not the
script's gentle rate); the speed mapping is open loop through the response curves;
the firmware has no REMOTE acceleration limit of its own below MAX_ACCEL.
"""

import math
import socket
import struct
import threading
import time

# Firmware constants (src/drive_constants.h, src/driveModes/lean_layout.h).
MAX_SPEED = 4.91744                 # m/s
CONTROLLER_MAX_SPEED = 0.5          # fraction of MAX_SPEED a full REMOTE command asks for
TRACK_M = 0.94
TURN_REFERENCE = 0.75               # lean::TurnReferenceKnobFraction
AUTH_STOPPED, AUTH_FAST = 0.45, 0.25
AUTH_FLAT, AUTH_FADE = 0.2, 0.5     # fractions of MAX_SPEED
FIRMWARE_TIMEOUT_MS = 100

HARD = dict(v=2.0, a=2.0, w=1.0)    # never above, whatever is asked
PRESETS = {
    "default": dict(v=1.0, a=1.0, w=0.5, label="Standard: 1.0 m/s, 1.0 m/s², 0.5 rad/s"),
    "parker": dict(v=0.5, a=0.5, w=0.25, label="Parker (half): 0.5 m/s, 0.5 m/s², 0.25 rad/s"),
}
HEARTBEAT_LOST_S = 0.2
TELEMETRY_LOST_S = 0.5
OVER = 1.3                          # watchdog: measured over 130% of the script (+ a margin) stops it
SEND_EVERY_S = 0.025                # 40 frames/s: the firmware drops to zero after 100 ms without one
COUNTDOWN_S = 5


class Refused(ValueError):
    pass


# ---------------------------------------------------------------- the script
class Script:
    """Phases of (speed, turn rate) targets, ramped at the script's acceleration."""

    def __init__(self, v, a, w, label="", mapper=None):
        for k, val in (("v", v), ("a", a), ("w", w)):
            if not (val > 0) or val > HARD[k] + 1e-9:
                raise Refused(f"{k}={val} is outside 0..{HARD[k]} (the hard limit)")
        self.v, self.a, self.w, self.label = v, a, w, label
        self.mapper = mapper or Mapper(*DEFAULT_EXPONENTS)
        # The handset frame is (speed + turn, speed - turn), each within -1..1, so speed
        # and turn share one budget (as with the handset's own joystick). Circle at the
        # fastest speed that still leaves room for the turn rate.
        self.vc = circle_speed(self.mapper, v, w)
        if self.vc < 0.2:
            raise Refused(f"the REMOTE mixer cannot turn at {w} rad/s while rolling; lower the turn rate")
        self.limits = dict(v=v, a=a, w=w, circle_v=round(self.vc, 2))
        self.phases = []
        self.t = 0.0
        self._build()
        self.duration = self.t

    @classmethod
    def build(cls, preset="default", mapper=None, **over):
        p = dict(PRESETS[preset])
        p.update({k: v for k, v in over.items() if v is not None})
        return cls(p["v"], p["a"], p["w"], p.get("label", preset), mapper)

    def _add(self, dur, v0, v1, w0, w1, say, kind):
        self.phases.append(dict(t0=self.t, dur=dur, v0=v0, v1=v1, w0=w0, w1=w1, say=say, kind=kind))
        self.t += dur

    def _build(self):
        v, a, w = self.v, self.a, self.w
        ramp = v / a
        wramp = max(1.0, w / 0.5)   # turn rate builds over at least 1 s
        self._add(3.0, 0, 0, 0, 0, "Sit still, hands where you keep them. Starting.", "rest")
        for k in range(3):
            n = f"Straight {k + 1} of 3"
            self._add(ramp, 0, v, 0, 0, f"{n}: speeding up", "accel")
            self._add(3.0, v, v, 0, 0, f"{n}: cruising", "cruise")
            self._add(ramp, v, 0, 0, 0, f"{n}: stopping", "brake")
            self._add(3.0, 0, 0, 0, 0, "Stopped. Sit still.", "rest")
        vc, cramp = self.vc, self.vc / a
        for side, word in ((1, "left"), (-1, "right")):
            self._add(cramp, 0, vc, 0, 0, f"Circle {word}: speeding up", "accel")
            self._add(wramp, vc, vc, 0, side * w, f"Circle {word}: turning in", "turnin")
            self._add(8.0, vc, vc, side * w, side * w, f"Circle {word}: holding the circle", "circle")
            self._add(wramp, vc, vc, side * w, 0, f"Circle {word}: straightening", "turnout")
            self._add(cramp, vc, 0, 0, 0, f"Circle {word}: stopping", "brake")
            self._add(3.0, 0, 0, 0, 0, "Stopped. Sit still.", "rest")

    def phase_at(self, t):
        for p in self.phases:
            if p["t0"] <= t < p["t0"] + p["dur"]:
                return p
        return None

    def target(self, t):
        """(m/s, rad/s) at script time t; zero outside the script."""
        p = self.phase_at(t)
        if p is None:
            return 0.0, 0.0
        f = (t - p["t0"]) / p["dur"] if p["dur"] > 0 else 1.0
        v = p["v0"] + (p["v1"] - p["v0"]) * f
        w = p["w0"] + (p["w1"] - p["w0"]) * f
        return min(v, HARD["v"]), max(-HARD["w"], min(HARD["w"], w))

    def next_phase(self, t):
        later = [p for p in self.phases if p["t0"] > t]
        return later[0] if later else None


# ---------------------------------------------------------------- frame mapping
def exponent_from_knee(knee):
    """Settings 30/31 are (knee in, knee out); the firmware's exponent is log(out)/log(in)."""
    k_in, k_out = float(knee[0]), float(knee[1])
    if not (0 < k_in < 1 and 0 < k_out < 1):
        raise Refused(f"response knee {knee} is not inside (0, 1)")
    return math.log(k_out) / math.log(k_in)


def turn_authority(v):
    frac = abs(v) / MAX_SPEED
    f = max(0.0, min(1.0, (frac - AUTH_FLAT) / (AUTH_FADE - AUTH_FLAT)))
    return AUTH_STOPPED + f * (AUTH_FAST - AUTH_STOPPED)


class Mapper:
    """(m/s, rad/s) -> the handset's (left, right) in -1..1, by inverting the firmware's
    shaping. Positive turn rate = left (right wheel faster), as in brake_lean_comp.h."""

    def __init__(self, speed_exp, turn_exp):
        for e in (speed_exp, turn_exp):
            if not (0.3 <= e <= 5.0):
                raise Refused(f"response exponent {e:.2f} is implausible; not driving")
        self.se, self.te = speed_exp, turn_exp

    def raw(self, v, w):
        s_shaped = v / (CONTROLLER_MAX_SPEED * MAX_SPEED)
        # wheels = 0.5 x MAX x (s' +- T'), so vL - vR = MAX x T' and yaw (left +) = -MAX x T' / track
        T = -w * TRACK_M / MAX_SPEED
        t_shaped = T / (turn_authority(v) * TURN_REFERENCE)
        s = math.copysign(abs(s_shaped) ** (1.0 / self.se), s_shaped) if s_shaped else 0.0
        t = math.copysign(abs(t_shaped) ** (1.0 / self.te), t_shaped) if t_shaped else 0.0
        return s + t, s - t

    def frame(self, v, w):
        left, right = self.raw(v, w)
        return max(-1.0, min(1.0, left)), max(-1.0, min(1.0, right))

    def predict(self, left, right, v_now=None):
        """The firmware's wheel speeds (m/s mean, rad/s) for a frame: the check on frame()."""
        s, t = 0.5 * (left + right), 0.5 * (left - right)
        s_shaped = math.copysign(abs(s) ** self.se, s)
        t_shaped = math.copysign(abs(t) ** self.te, t)
        v = CONTROLLER_MAX_SPEED * MAX_SPEED * s_shaped
        T = t_shaped * turn_authority(v if v_now is None else v_now) * TURN_REFERENCE
        w = -T * MAX_SPEED / TRACK_M
        return v, w


DEFAULT_EXPONENTS = (exponent_from_knee((0.5, 0.25)), exponent_from_knee((0.35, 0.20)))  # firmware defaults


def circle_speed(mapper, v, w, room=0.95):
    """The fastest speed <= v at which turn rate w still fits the frame (no wheel over
    `room` of full), by bisection; 0 if even standing still it does not fit."""
    def fits(x):
        left, right = mapper.raw(x, w)
        return max(abs(left), abs(right)) <= room
    if fits(v):
        return v
    lo, hi = 0.0, v
    if not fits(0.05):
        return 0.0
    for _ in range(30):
        mid = 0.5 * (lo + hi)
        lo, hi = (mid, hi) if fits(mid) else (lo, mid)
    return lo


def drive_packet(left, right):
    """One COBS-framed drive packet, with a leading zero that closes any partial frame."""
    li = int(round(max(-1.0, min(1.0, left)) * 32767))
    ri = int(round(max(-1.0, min(1.0, right)) * 32767))
    data = bytes([0x01]) + struct.pack("<hh", li, ri)
    return b"\x00" + cobs_encode(data)


def cobs_encode(data):
    out, block = bytearray(), bytearray()
    for byte in data:
        if byte == 0:
            out += bytes([len(block) + 1]) + block
            block = bytearray()
        else:
            block.append(byte)
            if len(block) == 254:
                out += b"\xff" + block
                block = bytearray()
    out += bytes([len(block) + 1]) + block
    return bytes(out) + b"\x00"


# ---------------------------------------------------------------- links
class BridgeLink:
    """A WebSocket client on the tap's bridge (ws://127.0.0.1:8766). Drains everything the
    bridge sends back (every byte from the chair): a client that stopped reading would
    fill its socket and stall the tap itself."""

    def __init__(self, host="127.0.0.1", port=8766, timeout=2.0):
        import base64
        import os
        self.sock = socket.create_connection((host, port), timeout=timeout)
        key = base64.b64encode(os.urandom(16)).decode()
        self.sock.sendall((f"GET / HTTP/1.1\r\nHost: {host}:{port}\r\nUpgrade: websocket\r\nConnection: Upgrade\r\n"
                           f"Sec-WebSocket-Key: {key}\r\nSec-WebSocket-Version: 13\r\n\r\n").encode())
        head = b""
        while b"\r\n\r\n" not in head:
            chunk = self.sock.recv(1024)
            if not chunk:
                raise ConnectionError("the tap's bridge closed the connection")
            head += chunk
        if b" 101 " not in head.split(b"\r\n")[0]:
            raise ConnectionError("the tap's bridge refused the WebSocket")
        self.sock.settimeout(0.5)
        self.alive = True
        self.sent = 0
        self.lock = threading.Lock()
        threading.Thread(target=self._drain, daemon=True).start()

    def _drain(self):
        while self.alive:
            try:
                if not self.sock.recv(65536):
                    self.alive = False
            except socket.timeout:
                continue
            except OSError:
                self.alive = False

    def send(self, payload):
        import os
        mask = os.urandom(4)
        n = len(payload)
        head = bytes([0x82]) + (bytes([0x80 | n]) if n < 126 else bytes([0x80 | 126]) + struct.pack(">H", n))
        body = bytes(b ^ mask[i % 4] for i, b in enumerate(payload))
        with self.lock:
            self.sock.sendall(head + mask + body)
            self.sent += 1

    def close(self):
        self.alive = False
        try:
            self.sock.close()
        except OSError:
            pass


class FakeLink:
    """Records frames instead of sending them (PITWALL_FAKE_CHAIR, tests)."""

    def __init__(self):
        self.frames = []
        self.alive = True
        self.sent = 0

    def send(self, payload):
        self.frames.append((time.monotonic(), payload))
        self.sent += 1

    def close(self):
        self.alive = False


# ---------------------------------------------------------------- the driver
class Driver:
    """Runs one script. tick() is called every SEND_EVERY_S by a thread (or a test).

    state: armed -> countdown -> running -> done | stopped
    telemetry(): (age_s, mode, measured m/s, measured rad/s) from the live rows.
    """

    def __init__(self, script, mapper, link, telemetry, now=time.monotonic, on_change=None):
        self.script, self.mapper, self.link = script, mapper, link
        self.telemetry, self.now = telemetry, now
        self.on_change = on_change or (lambda d: None)
        self.state = "armed"
        self.why = ""
        self.heartbeat = None
        self.t_start = None
        self.frames = 0
        self.max_v = self.max_w = 0.0
        self.lock = threading.RLock()

    # the page
    def beat(self):
        with self.lock:
            self.heartbeat = self.now()

    def start(self):
        with self.lock:
            if self.state != "armed":
                raise Refused(f"not armed (state {self.state})")
            if self.heartbeat is None or self.now() - self.heartbeat > HEARTBEAT_LOST_S:
                raise Refused("hold the button first: no heartbeat from the page")
            self.state = "countdown"
            self.t_start = self.now()
        self.on_change(self.status())

    def stop(self, why):
        with self.lock:
            if self.state in ("done", "stopped"):
                return
            self.state, self.why = "stopped", why
        self.on_change(self.status())

    # the loop
    def elapsed(self):
        return None if self.t_start is None else self.now() - self.t_start

    def tick(self):
        # The chair's data first, outside this driver's lock: the host's telemetry takes
        # its own lock, and the host may hold that while asking for status().
        age, mode, v, w = self.telemetry()
        with self.lock:
            if self.state not in ("countdown", "running"):
                return None
            t = self.now()
            if self.heartbeat is None or t - self.heartbeat > HEARTBEAT_LOST_S:
                self.state, self.why = "stopped", "dead man released (no heartbeat for 200 ms): stopped sending"
            else:
                if age is None or age > TELEMETRY_LOST_S:
                    self.state, self.why = "stopped", "lost the chair's live data: stopped sending"
                elif mode != "REMOTE":
                    self.state, self.why = "stopped", f"the chair is in {mode}, not REMOTE: stopped sending"
                else:
                    sc = self.script
                    if v is not None:
                        self.max_v = max(self.max_v, abs(v))
                    if w is not None:
                        self.max_w = max(self.max_w, abs(w))
                    if v is not None and abs(v) > sc.v * OVER + 0.2:
                        self.state, self.why = "stopped", f"measured {abs(v):.2f} m/s, over the script's {sc.v}: stopped"
                    elif w is not None and abs(w) > sc.w * OVER + 0.3:
                        self.state, self.why = "stopped", (f"measured turn {abs(w):.2f} rad/s, over the script's "
                                                           f"{sc.w}: stopped")
            if self.state == "stopped":
                stopped = True
            else:
                stopped = False
                el = t - self.t_start
                if self.state == "countdown" and el >= COUNTDOWN_S:
                    self.state = "running"
                if self.state == "countdown":
                    left = right = 0.0
                else:
                    st = el - COUNTDOWN_S
                    if st >= self.script.duration + 0.5:
                        self.state, self.why = "done", "script finished"
                        left = right = 0.0
                    else:
                        v, w = self.script.target(st)
                        left, right = self.mapper.frame(v, w)
                try:
                    self.link.send(drive_packet(left, right))
                    self.frames += 1
                except OSError as ex:
                    self.state, self.why = "stopped", f"the Bluetooth bridge failed ({ex}): stopped sending"
                    stopped = True
        if stopped or self.state == "done":
            self.on_change(self.status())
        return self.state

    def status(self):
        with self.lock:
            el = self.elapsed()
            st = None if el is None else el - COUNTDOWN_S
            p = self.script.phase_at(st) if st is not None and st >= 0 else None
            nxt = self.script.next_phase(st if st is not None else -1)
            count = None
            if self.state == "countdown" and el is not None:
                count = max(1, math.ceil(COUNTDOWN_S - el))
            return dict(state=self.state, why=self.why, t=None if st is None else round(st, 2),
                        duration=round(self.script.duration, 1), countdown=count,
                        say=p["say"] if p else ("Starting in" if self.state == "countdown" else ""),
                        next=nxt["say"] if nxt else "", next_in=round(nxt["t0"] - st, 1) if nxt and st is not None else None,
                        frames=self.frames, max_v=round(self.max_v, 2), max_w=round(self.max_w, 2),
                        limits=self.script.limits, label=self.script.label)


def run_driver(driver, period=SEND_EVERY_S):
    """The sending loop, on its own thread. Ends when the driver is done or stopped."""
    while True:
        state = driver.tick()
        if state not in ("countdown", "running"):
            try:
                driver.link.close()
            except Exception:
                pass
            return
        time.sleep(period)
