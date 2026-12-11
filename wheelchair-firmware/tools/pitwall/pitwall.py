r"""Pit Wall: the LEAN tuning page where the team and the agent work one loop together.

The team rides, watches live data, drops marks and notes, and applies changes from
cards. The agent reads what they sent plus the data, then puts the next change on a
card in plain words: what changes, what it should feel like in the game, and what to
watch for. Every press and every agent post goes into one history file, stamped with
wall time and the chair's own clock (time_ms), so the history lines up with the
data. The page shows whether the agent is listening.

Run with Windows Python, standard library only (pyserial is optional, for the USB chip):

    python -X utf8 tools\pitwall\pitwall.py up          # start it (survives the thread), print the URL, open it
    python -X utf8 tools\pitwall\pitwall.py watch       # AGENT: run under Monitor; one line per thing to act on
    python -X utf8 tools\pitwall\pitwall.py context [N] # AGENT: the full bundle behind send #N (default: latest)
    python -X utf8 tools\pitwall\pitwall.py say "text" [--title T]
    python -X utf8 tools\pitwall\pitwall.py propose --title T --change C --gameplay G --watch W [--undo U] [--risk R]
                    (--build D+C | --flash DIR STAMP | --set "name=value" [--set ...] [--save])
    python -X utf8 tools\pitwall\pitwall.py withdraw ID [--why W]
    python -X utf8 tools\pitwall\pitwall.py events [--last 40] [--json]
    python -X utf8 tools\pitwall\pitwall.py status | down
    python -X utf8 tools\pitwall\pitwall.py serve [--port 7788]   # the server itself, in the foreground
    python -X utf8 tools\pitwall\pitwall.py up --booth [--no-pull]  # the public booth screen (/booth) + autopilot

History: logs\pitwall\<date>\events.jsonl in the main checkout (local, never edited,
only appended). Builds for the library: tools\pitwall\builds.json.

The Tune panel (auto-tuning lean compensation, docs/AUTO-TUNE-ROUTINE.md) runs
tools/autotune: rep finding and scoring on the live lines, the step rule, rider
profiles (logs\pitwall\riders.json, seeded from tools\pitwall\riders.json), the
12/08 study's fits, and the guarded REMOTE sit-still run.

Testing without a chair: PITWALL_HOME (history and profiles), PITWALL_LIVE (a CSV to
tail; `pitwall.py replay LOG OUT.csv` writes one at real speed), --port 7799, and
PITWALL_FAKE_CHAIR=1: settings writes go to an in-memory fake chair (read back as
usual) and REMOTE frames are recorded, never sent. The page says FAKE CHAIR.
"""

import argparse
import collections
import datetime as dt
import json
import os
import queue
import re
import subprocess
import sys
import threading
import time
import urllib.error
import urllib.parse
import urllib.request
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

HERE = os.path.dirname(os.path.abspath(__file__))
TOOLS = os.path.dirname(HERE)
ROOT = os.path.dirname(TOOLS)  # wheelchair-firmware in the main checkout
sys.path.insert(0, TOOLS)
from autotune import engine as tune_engine, fits as tune_fits, gains as tune_gains  # noqa: E402
from autotune import profiles as tune_profiles, remote as tune_remote  # noqa: E402
PAGE = os.path.join(HERE, "page")
PORT = 7788
# The folder the option builds come from (branch charles/options-integrated, 2026-12-09).
# Override with PITWALL_WORK if the worktree moves.
WORK = os.environ.get("PITWALL_WORK") or (
    "C:/Users/CharlesFriley/Projects/LEAN-tuning/wheelchair-firmware")
LIVE = os.environ.get("PITWALL_LIVE") or os.path.join(ROOT, "logs", "live", "current.csv")
SD_DIR = os.path.join(ROOT, "logs", "sd")
FLASH_TARGET = os.path.join(TOOLS, "flash_target.json")
PY = sys.executable.replace("pythonw.exe", "python.exe")
NO_WINDOW = getattr(subprocess, "CREATE_NO_WINDOW", 0)
HOME = os.environ.get("PITWALL_HOME") or os.path.join(ROOT, "logs", "pitwall")
FAKE = os.environ.get("PITWALL_FAKE_CHAIR") == "1"

# Kinds that wake the agent at once. Notes and marks wait for the team's Send, and
# go with it; everything that changes the chair or ends a ride wakes it.
WAKE = {"send", "apply", "flash", "tap", "pull", "btpull", "ride", "result", "fault", "stamp", "rider", "hello",
        "tune", "autoapply", "profile", "drive", "fit"}  # tune reps (tunerep) wait, like notes
LIVE_KEYS = ["time_ms", "F", "B", "L", "R", "total", "speed", "turn", "leftTargetRPM", "rightTargetRPM",
             "leftSmoothedRPM", "rightSmoothedRPM", "leftActualRPM", "rightActualRPM",
             "leftBoostCurrent", "rightBoostCurrent", "stopped", "mode"]


def now_iso():
    return dt.datetime.now().isoformat(timespec="milliseconds")


# ===================================================================== the server

class Wall:
    def __init__(self):
        day = dt.date.today().isoformat()
        self.dir = os.path.join(HOME, day)
        os.makedirs(self.dir, exist_ok=True)
        self.path = os.path.join(self.dir, "events.jsonl")
        self.lock = threading.RLock()
        self.events, self.proposals = [], {}
        self.subs = []
        self.agent_seen = 0          # last event id the agent's watcher printed
        self.agent_poll = 0.0        # last time the watcher asked
        self.agent_cv = threading.Condition(self.lock)
        self.live = collections.deque(maxlen=20 * 120)
        self.header = []
        self.chair_ms = None
        self.live_at = 0.0
        self.rate = 0.0
        self.mode = None
        self.stamp = None
        self.usb = False
        self.job = None
        self.ride = None             # {"n":, "start_id":, "t0":}
        self.rider = None
        self.recent_text = {}
        self.drive = None            # the REMOTE sit-still run (DriveCtl)
        self.capture = None          # lines kept for the sit-still fit while a run is armed
        self._load()
        self.library = self._library()
        for b in self.library:
            self.proposals[b["pid"]] = b
        self.tune = tune_engine.Engine(tune_hooks(), tune_profiles.Profiles(os.path.join(HOME, "riders.json")))
        if not self.events:
            self.add("system", "hello", text="Pit Wall opened for the day. History file: " + self.path)

    # ---------------------------------------------------------- history
    def _load(self):
        try:
            with open(self.path, encoding="utf-8") as f:
                for line in f:
                    if line.strip():
                        self._apply(json.loads(line))
        except OSError:
            pass
        try:
            self.agent_seen = json.load(open(os.path.join(self.dir, "agent.json")))["seen"]
        except (OSError, ValueError, KeyError):
            self.agent_seen = 0

    def _library(self):
        try:
            items = json.load(open(os.path.join(HERE, "builds.json"), encoding="utf-8"))
        except (OSError, ValueError):
            return []
        out = []
        for b in items:
            out.append(dict(pid="lib-" + b["name"], source="library", status="open",
                            title=b["title"], change=b["change"], gameplay=b["gameplay"],
                            watch=b.get("watch", ""), undo=b.get("undo", "Flash the previous build."),
                            risk=b.get("risk", ""), stamp=b.get("stamp"),
                            action=dict(type="build", option=b["name"])))
        return out

    def _apply(self, e):
        """Fold one event into the state. Used when loading and when adding."""
        self.events.append(e)
        k = e["kind"]
        if k == "propose":
            p = dict(e["data"])
            p.update(pid=str(e["id"]), source=p.get("source", "agent"), status="open", at=e["id"])
            self.proposals[p["pid"]] = p
        elif k in ("withdraw", "apply", "result") and e.get("data", {}).get("pid") in self.proposals:
            p = self.proposals[e["data"]["pid"]]
            if p.get("source") == "library":
                p["last"] = {"withdraw": "withdrawn", "apply": "applying", "result": e["data"].get("status")}[k]
            else:
                p["status"] = {"withdraw": "withdrawn", "apply": "applying",
                               "result": e["data"].get("status", "done")}[k]
        elif k == "ride":
            if e["data"].get("state") == "start":
                self.ride = dict(n=e["data"]["n"], start_id=e["id"], t0=e["ts"])
            else:
                self.ride = None
        elif k == "rider":
            self.rider = e["data"].get("name")
        elif k == "stamp":
            self.stamp = e["data"].get("stamp")

    def add(self, who, kind, text="", data=None):
        with self.lock:
            e = dict(id=(self.events[-1]["id"] + 1) if self.events else 1, ts=now_iso(),
                     chair_ms=self.chair_ms if time.time() - self.live_at < 3 else None,
                     ride=self.ride["n"] if self.ride else None, who=who, kind=kind, text=text, data=data or {})
            self._apply(e)
            with open(self.path, "a", encoding="utf-8", newline="\n") as f:
                f.write(json.dumps(e, ensure_ascii=False) + "\n")
            self.push("event", e)
            if kind in ("propose", "withdraw", "apply", "result"):
                self.push("proposals", self.proposal_list())
            self.agent_cv.notify_all()
            return e

    def proposal_list(self):
        return sorted(self.proposals.values(), key=lambda p: (p["source"] == "library", -int(p.get("at", 0))))

    # ---------------------------------------------------------- page stream
    def push(self, kind, payload):
        msg = f"event: {kind}\ndata: {json.dumps(payload, ensure_ascii=False)}\n\n".encode()
        for q in list(self.subs):
            try:
                q.put_nowait(msg)
            except queue.Full:
                pass

    def status(self):
        target = {}
        try:
            target = json.load(open(FLASH_TARGET, encoding="utf-8"))
        except (OSError, ValueError):
            pass
        alive = time.time() - self.live_at < 3
        return dict(live=alive, rate=round(self.rate, 1) if alive else 0, mode=self.mode if alive else None,
                    stamp=self.stamp, usb=self.usb, staged=dict(expect=target.get("expect"), what=target.get("what")),
                    agent=time.time() - self.agent_poll < 45, agent_seen=self.agent_seen, fake=FAKE,
                    job=self.job and dict(title=self.job["title"], lines=self.job["lines"][-6:]),
                    ride=self.ride, rider=self.rider, chair_ms=self.chair_ms if alive else None)

    def snapshot(self):
        # The tune engine and the REMOTE driver have their own locks and call back into
        # this one, so their status is taken outside it (lock order: theirs, then W's).
        tune = self.tune.status()
        drive = self.drive.status() if self.drive else None
        with self.lock:
            return dict(events=self.events[-600:], proposals=self.proposal_list(), status=self.status(),
                        header=LIVE_KEYS, live=list(self.live)[-20 * 30:], tune=tune, drive=drive)

    # ---------------------------------------------------------- agent inbox
    def wake_events(self, after):
        return [e for e in self.events if e["id"] > after and e["kind"] in WAKE and e["who"] != "agent"]

    def bundle(self, send_id=None):
        """Everything behind one Send: the text, what happened since the last Send, the data to read."""
        sends = [e for e in self.events if e["kind"] == "send"]
        if send_id is None and sends:
            send = sends[-1]
        else:
            send = next((e for e in sends if e["id"] == send_id), None)
        end = send["id"] if send else self.events[-1]["id"]
        prev = max([e["id"] for e in sends if e["id"] < end] or [0])
        window = [e for e in self.events if prev < e["id"] <= end]
        rides = []
        for e in window:
            if e["kind"] == "ride":
                rides.append(f'ride {e["data"]["n"]} {e["data"]["state"]} at {e["ts"][11:19]} chair_ms={e["chair_ms"]}')
        return dict(send=send, since=prev, events=window, rides=rides, status=self.status(),
                    files=dict(live=LIVE, sd=SD_DIR, history=self.path))


W = None


# ===================================================================== background loops

def tail_live():
    """Follow logs\\live\\current.csv (written by chair_tap.py) and stream rows to the page."""
    pos, header, stamp_seen = None, [], None
    times = collections.deque(maxlen=60)
    while True:
        try:
            size = os.path.getsize(LIVE)
        except OSError:
            time.sleep(1)
            continue
        if pos is None or size < pos:
            with open(LIVE, encoding="utf-8", errors="replace") as f:
                head = f.readline().strip()
            header = head.split(",")
            W.tune.feed(head)
            pos = size if pos is None else 0
        if size == pos:
            time.sleep(0.05)
            continue
        with open(LIVE, "rb") as f:
            f.seek(pos)
            chunk = f.read()
        cut = chunk.rfind(b"\n")
        if cut < 0:
            time.sleep(0.05)
            continue
        pos += cut + 1
        rows = []
        for line in chunk[:cut].decode("utf-8", "replace").splitlines():
            if line.startswith("host_time,"):
                # a new tap file (or one that was empty when the server started)
                header = line.strip().split(",")
                W.tune.feed(line)
                continue
            W.tune.feed(line)
            if W.capture is not None:
                W.capture.append(line)
            parts = line.split(",")
            if len(parts) < 2:
                continue
            if parts[1].strip().isdigit() and len(parts) == len(header):
                d = dict(zip(header, parts))
                row = []
                for k in LIVE_KEYS:
                    v = d.get(k, "")
                    try:
                        x = float(v) if k != "mode" else v.strip()
                        # nan/inf would go out as NaN/Infinity, which the pages' JSON.parse rejects
                        row.append(None if k != "mode" and (x != x or x in (float("inf"), float("-inf"))) else x)
                    except ValueError:
                        row.append(None)
                # Bluetooth drops bytes and glues lines together ("LEANDBG R ..."): keep only clean rows.
                if not re.fullmatch(r"[A-Z_]{2,12}", row[-1] or "") or row[0] is None:
                    continue
                rows.append(row)
                times.append(time.time())
            else:
                stamp_seen = chair_text(",".join(parts[1:]).strip(), stamp_seen)
        if rows:
            with W.lock:
                W.live.extend(rows)
                W.chair_ms = int(rows[-1][0] or 0)
                W.live_at = time.time()
                if len(times) > 5:
                    W.rate = (len(times) - 1) / max(0.001, times[-1] - times[0])
                mode = rows[-1][-1]
                if mode and mode != W.mode:
                    if W.mode is not None:
                        W.add("chair", "mode", text=f"Mode {W.mode} -> {mode}", data=dict(mode=mode))
                    W.mode = mode
            W.push("live", rows)


def chair_text(text, stamp_seen):
    """Pick the chair's text lines worth a place in the history."""
    # Exactly 8 hex digits: Bluetooth clips lines, and a clipped "ce3" read as a new build.
    m = re.match(r"DBG BOOT stamp=([0-9a-f]{8})(?![0-9a-f])", text)
    if m:
        s = m.group(1)
        if s != W.stamp:
            name = next((p["title"] for p in W.library if p.get("stamp") == s), "")
            W.add("chair", "stamp", text=f"The chair is running build {s}" + (f" ({name})" if name else ""),
                  data=dict(stamp=s))
        return s
    key = None
    if text.startswith("DBG VFAULT"):
        key, kind = re.sub(r"\d+ms", "", text), "fault"
    elif text.startswith("DBG EVT"):
        key, kind = re.sub(r"^DBG EVT \d+ ", "DBG EVT ", text), "chairnote"
    elif text.startswith("TAP "):
        key, kind = text, "tap"
    if key:
        last = W.recent_text.get(key, 0)
        if time.time() - last > (600 if kind == "chairnote" else 10):
            W.recent_text[key] = time.time()
            W.add("chair", kind, text=text[:300])
    return stamp_seen


def watch_usb():
    while True:
        try:
            from serial.tools import list_ports
            W.usb = any("16C0" in (p.hwid or "").upper() for p in list_ports.comports())
        except Exception:
            W.usb = False
        W.push("status", W.status())
        time.sleep(1)


# ===================================================================== jobs (one at a time)

def run_job(title, fn, pid=None):
    with W.lock:
        if W.job:
            return False
        W.job = dict(title=title, lines=[])

    def go():
        status, summary = "failed", ""
        try:
            status, summary = fn()
        except Exception as ex:  # a job must never take the server down
            summary = f"{type(ex).__name__}: {ex}"
        finally:
            with W.lock:
                lines = W.job["lines"][-12:]
                W.job = None
            W.add("system", "result", text=f"{title}: {summary}",
                  data=dict(pid=pid, status=status, lines=lines))
            p = W.proposals.get(pid) if pid else None
            if p and p.get("source") == "tuner":
                W.tune.card_done(pid, status, p["action"]["sets"])
    threading.Thread(target=go, daemon=True).start()
    return True


def job_line(text):
    with W.lock:
        if W.job:
            W.job["lines"].append(text)
    W.push("status", W.status())


def stream(cmd, cwd):
    """Run a command, pass each line to the page, return (exit code, all lines)."""
    lines = []
    p = subprocess.Popen(cmd, cwd=cwd, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True,
                         encoding="utf-8", errors="replace", creationflags=NO_WINDOW)
    for line in p.stdout:
        line = line.rstrip()
        if line:
            lines.append(line)
            job_line(line)
    return p.wait(), lines


def do_flash(what):
    code, lines = stream([PY, "-X", "utf8", os.path.join(TOOLS, "flash.py")], ROOT)
    last = next((l for l in reversed(lines) if "FLASH" in l), lines[-1] if lines else "no output")
    return ("applied" if code == 0 else "failed"), last.split(" ", 1)[-1]


def write_target(folder, expect, what):
    with open(FLASH_TARGET, "w", encoding="utf-8") as f:
        json.dump(dict(dir=folder, expect=expect, what=what), f, indent=1)


def job_for(p, flash=True):
    a = p["action"]
    if a["type"] == "build":
        def fn():
            code, lines = stream([PY, "-X", "utf8", os.path.join(WORK, "tools", "options_select.py"), a["option"]],
                                 WORK)
            text = "\n".join(lines)
            m = re.search(r'"expect"\s*:\s*"([0-9a-f]{8})"', text) or re.search(r"\b([0-9a-f]{8})\b", text)
            if code != 0 or not m:
                return "failed", "could not select " + a["option"]
            write_target(WORK, m.group(1), p["title"])
            job_line(f"Staged {a['option']} = {m.group(1)}")
            if not flash:
                return "staged", f"staged {m.group(1)}; plug in and press Flash"
            return do_flash(p["title"])
        return fn
    if a["type"] == "flash":
        def fn():
            write_target(a["dir"], a["expect"], p["title"])
            job_line(f"Staged {a['expect']} from {a['dir']}")
            if not flash:
                return "staged", f"staged {a['expect']}; plug in and press Flash"
            return do_flash(p["title"])
        return fn
    if a["type"] == "settings":
        return settings_fn(a["sets"], a.get("save"))
    raise ValueError("unknown action " + a["type"])


def job_pull():
    tool = os.path.join(WORK, "tools", "sd_pull.py")
    code, lines = stream([PY, "-X", "utf8", tool, "--dir", SD_DIR], ROOT)
    return ("applied" if code == 0 else "failed"), (lines[-1] if lines else "no output")


# Pull ride (BT): this long around each mark, note and Send (Charles 2026-12-09: "only pull the sections we care
# about"; the whole RAM log takes minutes over the radio).
BT_BEFORE_MS, BT_AFTER_MS = 10000, 5000


def bt_windows():
    """Chair-time windows [(from_ms, to_ms)] around the team's marks, notes and Sends since the last Pull ride
    (BT) that brought a file. Ones from before the chair's last power-on (chair_ms above its clock now) are left
    out: that RAM log is gone."""
    with W.lock:
        events = list(W.events)
        now_ms = W.chair_ms
    since = 0
    for e in events:
        if e["kind"] == "result" and e["text"].startswith("Pull ride (BT)") and \
                e["data"].get("status") in ("applied", "partial"):
            since = e["id"]
    return [(e["chair_ms"] - BT_BEFORE_MS, e["chair_ms"] + BT_AFTER_MS) for e in events
            if e["id"] > since and e["who"] == "human" and e["kind"] in ("mark", "note", "send")
            and e.get("chair_ms") is not None and (now_ms is None or e["chair_ms"] <= now_ms)]


def job_bt_pull(everything=False):
    """The ride log kept in the chair's RAM, over Bluetooth through the tap (tools/bt_pull.py, src/bt_log.h),
    into logs/sd like Pull SD: the marked windows (merged where they overlap), the last 30 s if nothing was
    marked, or everything. A pull cut short still keeps what came (status partial)."""
    if time.time() - W.live_at > 3:
        return "failed", "no Bluetooth data: press Connect BT first (chair on, in DISARM)"
    tool = os.path.join(TOOLS, "bt_pull.py")  # beside this page: WORK may predate it
    args = ["--all"] if everything else [f"--window={a}:{b}" for a, b in bt_windows()]
    if not args:
        job_line("Nothing marked since the last pull: the last 30 s")
    code, lines = stream([PY, "-X", "utf8", tool, "--dir", SD_DIR, *args], ROOT)
    status = "applied" if code == 0 else "partial" if code == 3 else "failed"
    return status, (lines[-1] if lines else "no output")


def job_tap():
    if time.time() - W.live_at < 3:
        return "applied", "Bluetooth data is already coming in"
    log = open(os.path.join(ROOT, "logs", "live", "tap-stdout.log"), "a", encoding="utf-8")
    subprocess.Popen([PY, "-X", "utf8", os.path.join(TOOLS, "chair_tap.py")], cwd=ROOT, stdout=log, stderr=log,
                     creationflags=NO_WINDOW)
    for _ in range(40):
        time.sleep(0.5)
        if time.time() - W.live_at < 3:
            return "applied", "Bluetooth connected, data coming in"
    return "failed", "the tap started but no data after 20 s (chair on? HC-06 paired?)"


# ===================================================================== booth (public showcase screen)
# `serve --booth` / `up --booth` (or PITWALL_BOOTH=1): the page at /booth plus an autopilot that keeps the
# Bluetooth tap running and, after each ride, quietly pulls that ride's RAM log. Nothing here writes settings
# or drives the chair. With PITWALL_LIVE set (testing) the autopilot starts no tap and only logs the pulls it
# would run. PITWALL_BOOTH_PULL=0 turns the auto-pull off.

BOOTH = os.environ.get("PITWALL_BOOTH") == "1"
BOOTH_PULL = os.environ.get("PITWALL_BOOTH_PULL", "1") != "0"
BOOTH_MEDIA = os.path.join(HERE, "booth-media")
BOOTH_VIDEO = {".mp4": "video/mp4", ".webm": "video/webm", ".m4v": "video/mp4", ".mov": "video/quicktime"}
BOOTH_PULL_WAIT_S, BOOTH_PULL_CAP_MS, BOOTH_PULL_TIMEOUT_S = 3.0, 70000, 120


def booth_tap_running():
    """Is any chair_tap.py running (ours or someone else's)? A second tap would fight for the HC-06 and
    truncate logs/live/current.csv, so the autopilot never starts one beside another."""
    try:
        r = subprocess.run(["powershell", "-NoProfile", "-Command",
                            "@(Get-CimInstance Win32_Process -Filter \"Name like 'python%'\" | Where-Object "
                            "{ $_.CommandLine -like '*chair_tap.py*' }).Count"],
                           capture_output=True, text=True, timeout=20, creationflags=NO_WINDOW)
        return int((r.stdout or "0").strip() or 0) > 0
    except (OSError, ValueError, subprocess.SubprocessError):
        return True  # can't tell: don't risk a second tap


def booth_pull(window):
    """One ride's RAM log over Bluetooth (tools/bt_pull.py), best effort, killed after a timeout."""
    a, b = window
    if os.environ.get("PITWALL_LIVE"):
        job_line(f"(test) would pull --window={a}:{b}")
        return "applied", f"test mode: would pull chair time {a}..{b}"
    if time.time() - W.live_at > 3:
        return "failed", "no Bluetooth data"
    p = subprocess.Popen([PY, "-X", "utf8", os.path.join(TOOLS, "bt_pull.py"), "--dir", SD_DIR,
                          f"--window={a}:{b}"], cwd=ROOT, stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
                         text=True, encoding="utf-8", errors="replace", creationflags=NO_WINDOW)
    killer = threading.Timer(BOOTH_PULL_TIMEOUT_S, p.kill)
    killer.daemon = True
    killer.start()
    lines = []
    try:
        for line in p.stdout:
            if line.strip():
                lines.append(line.rstrip())
                job_line(line.rstrip())
        code = p.wait()
    finally:
        killer.cancel()
    status = "applied" if code == 0 else "partial" if code == 3 else "failed"
    return status, (lines[-1] if lines else "no output")


def booth_loop():
    """The booth autopilot: keep the tap alive; after a LEAN ride with motion, pull it (best effort)."""
    tap, tap_tried = None, 0.0
    ride = None          # {"t0": chair_ms, "t1": chair_ms, "moved": bool}
    pending = None       # (due wall time, (from_ms, to_ms))
    seen = 0             # rows of W.live already looked at (by identity of the last one)
    last_row = None
    default_live = not os.environ.get("PITWALL_LIVE")
    while True:
        time.sleep(0.5)
        try:
            # --- the tap: start it at launch, restart it if it dies; never beside another one
            if default_live and time.time() - W.live_at > 3 and (tap is None or tap.poll() is not None) \
                    and time.time() - tap_tried > 20:
                tap_tried = time.time()
                if not booth_tap_running():
                    log = open(os.path.join(ROOT, "logs", "live", "tap-stdout.log"), "a", encoding="utf-8")
                    tap = subprocess.Popen([PY, "-X", "utf8", os.path.join(TOOLS, "chair_tap.py")], cwd=ROOT,
                                           stdout=log, stderr=log, creationflags=NO_WINDOW)
                    print(now_iso(), "booth: started the tap, pid", tap.pid, flush=True)
            # --- rides, from the rows the tail already parsed
            with W.lock:
                rows = list(W.live)[-200:]
            if rows and rows[-1] is not last_row:
                start = 0
                if last_row is not None:
                    for i in range(len(rows) - 1, -1, -1):
                        if rows[i] is last_row:
                            start = i + 1
                            break
                last_row = rows[-1]
                for r in rows[start:]:
                    t, mode = r[0], r[-1]
                    if mode == "LEAN":
                        if ride is None or t < ride["t1"] or t - ride["t1"] > 30000:
                            ride = dict(t0=t, t1=t, moved=False)
                        ride["t1"] = t
                        la, ra = r[LIVE_KEYS.index("leftActualRPM")], r[LIVE_KEYS.index("rightActualRPM")]
                        if (la is not None and abs(la) > 8) or (ra is not None and abs(ra) > 8):
                            ride["moved"] = True
                        pending = None
                    elif ride is not None:
                        if mode == "DISARM" and ride["moved"] and 0 <= t - ride["t1"] < 30000:
                            pending = (time.time() + BOOTH_PULL_WAIT_S,
                                       (int(max(ride["t0"], ride["t1"] - BOOTH_PULL_CAP_MS)), int(ride["t1"]) + 1000))
                        ride = None
            # --- the pull, once the chair has sat in DISARM a moment; skipped if a job is busy
            if pending and time.time() >= pending[0]:
                window, pending = pending[1], None
                if BOOTH_PULL and W.mode == "DISARM" and not W.job:
                    run_job("Pull ride (BT, booth)", lambda w=window: booth_pull(w))
        except Exception as ex:  # the autopilot must never take the server down
            print(now_iso(), "booth loop:", type(ex).__name__, ex, flush=True)
            time.sleep(2)


def booth_media_list():
    try:
        names = sorted(n for n in os.listdir(BOOTH_MEDIA) if os.path.splitext(n)[1].lower() in BOOTH_VIDEO)
    except OSError:
        names = []
    return [dict(name=n, url="/booth/media/" + urllib.parse.quote(n)) for n in names]


# ===================================================================== settings writes
# The chair takes Bluetooth settings writes in DISARM and in LEAN (main.cpp
# replyToConfiguration, since af2f394 on 2026-12-05); saving to EEPROM waits for DISARM.
# REMOTE and ASSIST refuse. Settings 123/125 and Option D's go to the tuning store a
# second after a change (DISARM, or LEAN with the wheels under 3 RPM).
WRITABLE_MODES = ("DISARM", "LEAN")


class FakeChair:
    """PITWALL_FAKE_CHAIR=1: an in-memory chair for testing the page end to end. Refuses
    outside DISARM/LEAN like the firmware, reads back what was set, and prints a DBG SET
    line into the tune engine as the new firmware does."""

    def __init__(self):
        self.values = tune_gains.defaults()
        self.lock = threading.Lock()

    def set(self, name, value):
        time.sleep(0.3)
        if W.mode is not None and W.mode not in WRITABLE_MODES:
            return False, "refused: switch the chair to DISARM and try again"
        with self.lock:
            if name not in self.values and name not in tune_gains.BY_NAME:
                return False, f"No setting matches '{name}'"
            self.values[name] = float(value)
        return True, ""

    def get(self, name):
        with self.lock:
            return self.values.get(name)

    def set_line(self):
        v = self.values
        g = lambda n: v.get(n, 0.0)  # noqa: E731
        d = tune_gains.d_build_for_stamp(W.stamp)
        return (f"DBG SET {W.chair_ms or 0} why=change b={g('Braking lean compensation'):.3f} "
                f"bf={g('Braking turn fade'):.2f} l={g('Launch lean compensation'):.3f} "
                f"t={g('Turn lean compensation'):.3f} rf=1.80 rb=1.50 rl=2.00 rr=2.00 "
                f"ifg={g('Intent forward gain'):.3f} isg={g('Intent side gain'):.3f} iyg={g('Intent yaw gain'):.3f} "
                f"ihz={g('Intent body frequency'):.2f} iz={g('Intent body damping'):.2f} d={1 if d else 0}")


FAKE_CHAIR = FakeChair() if FAKE else None


def settings_fn(sets, save=False):
    """A job: write each setting, read it back, fail on the first mismatch."""
    def fn():
        if time.time() - W.live_at > 3:
            return "failed", "no Bluetooth data: connect Bluetooth first (writes work in DISARM or LEAN)"
        if W.mode is not None and W.mode not in WRITABLE_MODES:
            return "failed", f"the chair is in {W.mode}: settings can be written in DISARM or LEAN only"
        report = []
        if FAKE_CHAIR:
            for st in sets:
                ok, why = FAKE_CHAIR.set(st["name"], st["value"])
                val = FAKE_CHAIR.get(st["name"])
                job_line(f"FAKE CHAIR: {st['name']} = {val}")
                if not ok:
                    return "failed", f"{st['name']}: {why} (fake chair)"
                report.append(f"{st['name']}={val} (confirmed)")
            W.tune.feed(time.strftime("%H:%M:%S.000") + "," + FAKE_CHAIR.set_line())
            return "applied", "; ".join(report) + " (FAKE CHAIR: nothing was sent)"
        cfg = os.path.join(TOOLS, "chair_config.py")
        for st in sets:
            code, lines = stream([PY, "-X", "utf8", cfg, "set", st["name"], str(st["value"])], ROOT)
            code2, got = stream([PY, "-X", "utf8", cfg, "get", st["name"], "--json"], ROOT)
            try:
                val = json.loads(got[-1]).get("value")
            except (ValueError, IndexError, AttributeError):
                val = None
            ok = val is not None and abs(float(val) - float(st["value"])) < 1e-3 * max(1, abs(float(st["value"])))
            report.append(f"{st['name']}={val} ({'confirmed' if ok else 'NOT confirmed'})")
            if not ok:
                hint = " The chair refuses writes outside DISARM and LEAN." if code == 3 else ""
                return "failed", "; ".join(report) + ". " + " ".join(lines[-2:]) + hint
        if save:
            code, lines = stream([PY, "-X", "utf8", cfg, "save"], ROOT)
            report.append("saved" if code == 0 else "save FAILED (saving needs DISARM)")
        return "applied", "; ".join(report) + " (read back over Bluetooth)"
    return fn


def read_setting(name):
    """One value over Bluetooth (read-only: allowed in any mode). None if unreadable."""
    if FAKE_CHAIR:
        return {"30": [0.5, 0.25], "31": [0.35, 0.20]}.get(str(name), FAKE_CHAIR.get(name))
    code, got = stream([PY, "-X", "utf8", os.path.join(TOOLS, "chair_config.py"), "get", str(name), "--json"], ROOT)
    try:
        return json.loads(got[-1]).get("value")
    except (ValueError, IndexError, AttributeError):
        return None


# ===================================================================== the Tune panel's hooks
def tune_hooks():
    def event(kind, text, data):
        return W.add("tuner", kind, text=text, data=data)

    def apply(sets, title, on_done):
        if W.job:
            return f"busy: {W.job['title']}"
        fn = settings_fn(sets)

        def job():
            status, summary = fn()
            on_done(status == "applied", summary)
            return status, summary
        return None if run_job(title, job) else "busy"

    def card(title, change, gameplay, watch, undo, sets):
        e = W.add("tuner", "propose", text=title,
                  data=dict(title=title, change=change, gameplay=gameplay, watch=watch, undo=undo, risk="",
                            source="tuner", action=dict(type="settings", sets=sets, save=False)))
        return str(e["id"])

    def withdraw(pid, why):
        W.add("tuner", "withdraw", text=why, data=dict(pid=str(pid)))

    return dict(event=event, apply=apply, card=card, withdraw=withdraw,
                d_build=lambda: tune_gains.d_build_for_stamp(W.stamp), rider=lambda: W.rider,
                job_busy=lambda: bool(W.job))


def tune_loop():
    """Score reps about twice a second, keep the panel fresh, push the REMOTE status."""
    last = 0.0
    while True:
        time.sleep(0.5)
        try:
            changed = W.tune.poll()
        except Exception as ex:  # the panel must never take the server down
            changed = True
            print(now_iso(), "tune poll failed:", repr(ex), flush=True)
        active = (W.tune.s and W.tune.s["state"] not in ("finished", "stopped")) or W.tune.still
        if changed or active or time.time() - last > 5:
            W.push("tune", W.tune.status())
            last = time.time()
        if W.drive:
            W.push("drive", W.drive.status())


# ===================================================================== fits
def live_lines_since(path, since_clock):
    """The header and the lines of a tap CSV from a time of day on (HH:MM:SS), read fast."""
    with open(path, encoding="utf-8", errors="replace") as f:
        head = f.readline().rstrip("\n")
        out = [head]
        for line in f:
            if line[:8] >= since_clock:
                out.append(line.rstrip("\n"))
    return out


def job_fit_turn(source):
    """arx turn fit on the latest ride: 'live' (the live CSV from the ride start, or the
    last 20 minutes) or 'sd' (the newest SD log)."""
    def go():
        try:
            if source == "sd":
                path = tune_fits.latest_log(os.path.join(SD_DIR, "no-live-here"), SD_DIR)
                if not path:
                    raise RuntimeError("no SD logs in " + SD_DIR + " (press Pull SD first)")
                T, what = tune_fits.tracks_for(path), os.path.basename(path)
            else:
                start = W.ride["t0"][11:19] if W.ride else time.strftime("%H:%M:%S",
                                                                          time.localtime(time.time() - 1200))
                T, what = tune_fits.tracks_for(lines=live_lines_since(LIVE, start)), f"live data since {start}"
            r = tune_fits.turn_from_ride(T)
            r["source"] = what
            if r.get("turn") is not None:
                cap = tune_gains.gain("turn")["hi"]
                flag = " That is ABOVE the firmware's 0.3 cap." if r["turn"] > cap else ""
                text = (f"Turn throw from {what}: about {r['turn']:.2f} in per m/s² (range {r['lo']} to {r['hi']})."
                        f"{flag} " + r["why"])
            else:
                text = f"Turn fit from {what}: no result. " + r.get("why", "")
        except Exception as ex:
            r = dict(kind="arx-turn", ok=False, why=f"{type(ex).__name__}: {ex}")
            text = "Turn fit failed: " + r["why"]
        W.tune.fit = r
        W.tune.changed = True
        W.add("tuner", "fit", text=text, data=r)
    threading.Thread(target=go, daemon=True).start()


def fit_still_and_card(lines, why):
    """After a sit-still run: the still fit, an event, and a card with the next values."""
    try:
        T = tune_fits.tracks_for(lines=lines)
        # The next value steps from what is in force; when the chair has not said (no DBG
        # SET on this build) and nothing was written, from the rider's profile, else the default.
        prof = W.tune.profiles.current(W.rider) if W.rider else {}
        cur = {k: next(v for v in (W.tune.in_force.get(n), prof.get(n), tune_gains.BY_NAME[n]["default"])
                       if v is not None) for k, n in tune_fits.NAMES.items()}
        r = tune_fits.still(T, cur)
    except Exception as ex:
        r = dict(kind="still", ok=False, why=f"{type(ex).__name__}: {ex}", gains={})
    r["source"] = why
    W.tune.fit = r
    W.tune.changed = True
    if not r["ok"]:
        W.add("tuner", "fit", text="Sit-still fit: no result. " + r.get("why", ""), data=r)
        return
    parts, sets = [], []
    for k, g in r["gains"].items():
        if g["fit"] is None:
            continue
        rng = f" ({g['lo']} to {g['hi']})" if g["lo"] is not None else ""
        parts.append(f"{g['name']}: fit {g['fit']:.2f}{rng}" + (" ABOVE the firmware cap" if g["above_cap"] else "")
                     + ("" if g["sure"] else " (range too wide to use)"))
        if g["next"] is not None and g["sure"] and (g["now"] is None or abs(g["next"] - g["now"]) > 0.004):
            sets.append(dict(name=g["name"], value=round(g["next"], 3)))
    text = "Sit-still fit (rider still, chair driving): " + "; ".join(parts)
    W.add("tuner", "fit", text=text, data=r)
    if sets and not tune_gains.d_build_for_stamp(W.stamp):
        W.add("tuner", "propose", text="Sit-still fit: next values",
              data=dict(title="Sit-still fit: next values", source="tuner",
                        change="; ".join(f"{s['name']} -> {s['value']}" for s in sets) +
                        " (each at most 0.1 from what is in force). " + text,
                        gameplay="If the fit is right, the chair rocks less in turns, stops and take-offs. "
                                 "The method was within 5% in simulation and has never been checked on a person.",
                        watch="Two minutes of normal riding, then ask the rider. Compare with the hand-tuned profile.",
                        undo="Re-apply the rider's profile from the Tune panel.", risk="",
                        action=dict(type="settings", sets=sets, save=False)))


# ===================================================================== the REMOTE sit-still run
RPM_MS = 1.899 / 60.0   # m/s per wheel RPM (24 in wheels)


def telemetry():
    """(age s, mode, measured m/s, measured rad/s, left positive) from the newest live row."""
    with W.lock:
        r = W.live[-1] if W.live else None
        age = time.time() - W.live_at if W.live_at else None
    if not r:
        return age, None, None, None
    lA, rA = r[LIVE_KEYS.index("leftActualRPM")], r[LIVE_KEYS.index("rightActualRPM")]
    if lA is None or rA is None or lA != lA or rA != rA:
        return age, r[-1], None, None
    return age, r[-1], 0.5 * (lA + rA) * RPM_MS, (rA - lA) * RPM_MS / tune_remote.TRACK_M


class DriveCtl:
    """One unlocked REMOTE run. Made only by an explicit unlock on the page (three boxes
    ticked and DRIVE typed), started only while the page holds the dead man, never
    restarted by itself: after it ends, it must be unlocked again."""

    UNLOCK_WORD = "DRIVE"
    CHECKS = ("spotter", "clear", "rider")

    def __init__(self, preset):
        if W.job:
            raise tune_remote.Refused(f"busy: {W.job['title']}")
        age, mode, v, w = telemetry()
        if age is None or age > tune_remote.TELEMETRY_LOST_S:
            raise tune_remote.Refused("no live data from the chair (connect Bluetooth)")
        if mode != "REMOTE":
            raise tune_remote.Refused(f"the chair is in {mode}: press REMOTE on the chair first (the laptop "
                                      "cannot change the mode)")
        if v is None or abs(v) > 0.1:
            raise tune_remote.Refused("the chair must be standing still")
        knees = [read_setting("30"), read_setting("31")]
        try:
            exps = [tune_remote.exponent_from_knee(k) for k in knees]
        except (TypeError, ValueError, IndexError) as ex:
            raise tune_remote.Refused(f"could not read the response curves (settings 30, 31): {ex}")
        self.mapper = tune_remote.Mapper(*exps)
        self.script = tune_remote.Script.build(preset, self.mapper)
        self.link = tune_remote.FakeLink() if FAKE else tune_remote.BridgeLink()
        self.token = os.urandom(8).hex()
        self.preset = preset
        self.armed_at = time.time()
        self.fit_done = False
        self.driver = tune_remote.Driver(self.script, self.mapper, self.link, telemetry, on_change=self.changed)
        W.capture = []

    def changed(self, st):
        W.add("tuner", "drive", text=f"REMOTE run {st['state']}" + (f": {st['why']}" if st["why"] else "") +
              f" (frames sent {st['frames']}, max {st['max_v']} m/s, {st['max_w']} rad/s)", data=st)
        if st["state"] in ("done", "stopped") and not self.fit_done:
            self.fit_done = True
            lines, W.capture = W.capture or [], None
            if (self.driver.elapsed() or 0) > tune_remote.COUNTDOWN_S + 15 and lines and W.tune.header:
                threading.Thread(target=fit_still_and_card,
                                 args=([W.tune.header] + lines, f"the REMOTE run ({st['state']})"),
                                 daemon=True).start()

    def start(self):
        self.driver.start()
        threading.Thread(target=tune_remote.run_driver, args=(self.driver,), daemon=True).start()

    def status(self):
        st = self.driver.status()
        st.update(preset=self.preset, fake=FAKE,
                  script=[dict(t0=round(p["t0"], 1), dur=round(p["dur"], 1), say=p["say"]) for p in self.script.phases])
        return st


def drive(b):
    """Every REMOTE-run button. Heartbeats are not history; everything else is."""
    k = b.get("kind")
    d = W.drive
    if k == "beat":
        if d and b.get("token") == d.token:
            d.driver.beat()
            return dict(ok=True, state=d.driver.state)
        return dict(error="not unlocked")
    if k == "arm":
        if d and d.driver.state in ("countdown", "running"):
            return dict(error="a run is going")
        checks = b.get("checks") or []
        if (b.get("word") or "").strip().upper() != DriveCtl.UNLOCK_WORD or \
                any(c not in checks for c in DriveCtl.CHECKS):
            return dict(error="Tick all three boxes and type DRIVE to unlock.")
        preset = b.get("preset") if b.get("preset") in tune_remote.PRESETS else "parker"
        try:
            W.drive = DriveCtl(preset)
        except (tune_remote.Refused, OSError, ConnectionError) as ex:
            W.add("human", "drive", text=f"REMOTE run: unlock refused: {ex}", data=dict(state="refused"))
            return dict(error=str(ex))
        W.add("human", "drive", text=f"REMOTE run unlocked ({tune_remote.PRESETS[preset]['label']}); waiting for "
              "someone to hold the button", data=dict(state="armed", preset=preset, limits=W.drive.script.limits))
        return dict(ok=True, token=W.drive.token, status=W.drive.status())
    if k == "start":
        if not d or b.get("token") != d.token:
            return dict(error="unlock first")
        if time.time() - d.armed_at > 120:
            return dict(error="the unlock is older than 2 minutes: unlock again")
        if W.mode != "REMOTE":
            return dict(error=f"the chair is in {W.mode}, not REMOTE")
        try:
            d.start()
        except tune_remote.Refused as ex:
            return dict(error=str(ex))
        W.add("human", "drive", text="REMOTE run: countdown started (button held)", data=dict(state="countdown"))
        return dict(ok=True)
    if k == "stop":
        if d:
            d.driver.stop(b.get("why") or "stopped from the page")
        return dict(ok=True)
    return dict(error="unknown " + str(k))


# ===================================================================== HTTP

class Handler(BaseHTTPRequestHandler):
    def log_message(self, *a):
        pass

    def send_json(self, obj, code=200):
        body = json.dumps(obj, ensure_ascii=False).encode()
        self.send_response(code)
        self.send_header("Content-Type", "application/json; charset=utf-8")
        self.send_header("Content-Length", str(len(body)))
        self.end_headers()
        self.wfile.write(body)

    def do_GET(self):
        path, _, qs = self.path.partition("?")
        q = dict(x.split("=", 1) for x in qs.split("&") if "=" in x)
        if path in ("/", "/index.html"):
            return self.file("index.html", "text/html")
        if path in ("/app.js", "/app.css", "/tune.js"):
            return self.file(path[1:], "text/javascript" if path.endswith("js") else "text/css")
        if path in ("/booth", "/booth/"):
            return self.file("booth.html", "text/html")
        if path in ("/booth.js", "/booth.css", "/booth-logo.svg"):
            return self.file(path[1:], {"js": "text/javascript", "css": "text/css", "svg": "image/svg+xml"}[
                path.rsplit(".", 1)[1]])
        if path == "/booth/replay.json":
            return self.media(os.path.join(BOOTH_MEDIA, "replay.json"), "application/json")
        if path == "/booth/media/":
            return self.send_json(booth_media_list())
        if path.startswith("/booth/media/"):
            name = os.path.basename(urllib.parse.unquote(path[len("/booth/media/"):]))
            ctype = BOOTH_VIDEO.get(os.path.splitext(name)[1].lower())
            if not ctype:
                return self.send_error(404)
            return self.media(os.path.join(BOOTH_MEDIA, name), ctype)
        if path == "/api/ping":
            return self.send_json(dict(ok=True, history=W.path, booth=BOOTH))
        if path == "/api/state":
            return self.send_json(W.snapshot())
        if path == "/api/stream":
            return self.sse()
        if path == "/api/agent/wait":
            return self.agent_wait(float(q.get("timeout", 25)))
        if path == "/api/context":
            return self.send_json(W.bundle(int(q["id"]) if q.get("id") else None))
        if path == "/api/events":
            return self.send_json(W.events[-int(q.get("last", 40)):])
        self.send_error(404)

    def file(self, name, ctype):
        try:
            body = open(os.path.join(PAGE, name), "rb").read()
        except OSError:
            return self.send_error(404)
        self.send_response(200)
        self.send_header("Content-Type", ctype + "; charset=utf-8")
        self.send_header("Cache-Control", "no-store")
        self.send_header("Content-Length", str(len(body)))
        self.end_headers()
        self.wfile.write(body)

    def media(self, full, ctype):
        """A booth file with HTTP Range support (video needs it to seek and loop)."""
        try:
            size = os.path.getsize(full)
            f = open(full, "rb")
        except OSError:
            return self.send_error(404)
        with f:
            a, b, code = 0, size - 1, 200
            m = re.fullmatch(r"bytes=(\d*)-(\d*)", (self.headers.get("Range") or "").strip())
            if m and size:
                if m.group(1):
                    a = int(m.group(1))
                    b = min(int(m.group(2)), size - 1) if m.group(2) else size - 1
                elif m.group(2):
                    a = max(0, size - int(m.group(2)))
                if a > b or a >= size:
                    self.send_response(416)
                    self.send_header("Content-Range", f"bytes */{size}")
                    self.send_header("Content-Length", "0")
                    self.end_headers()
                    return
                code = 206
            self.send_response(code)
            self.send_header("Content-Type", ctype)
            self.send_header("Accept-Ranges", "bytes")
            self.send_header("Cache-Control", "no-cache")
            self.send_header("Content-Length", str(b - a + 1))
            if code == 206:
                self.send_header("Content-Range", f"bytes {a}-{b}/{size}")
            self.end_headers()
            f.seek(a)
            left = b - a + 1
            try:
                while left > 0:
                    chunk = f.read(min(256 * 1024, left))
                    if not chunk:
                        break
                    self.wfile.write(chunk)
                    left -= len(chunk)
            except (ConnectionError, OSError):
                pass  # the browser cancels ranges all the time while seeking

    def sse(self):
        self.send_response(200)
        self.send_header("Content-Type", "text/event-stream")
        self.send_header("Cache-Control", "no-store")
        self.end_headers()
        q = queue.Queue(maxsize=2000)
        W.subs.append(q)
        try:
            self.wfile.write(f"event: snapshot\ndata: {json.dumps(W.snapshot(), ensure_ascii=False)}\n\n".encode())
            self.wfile.flush()
            while True:
                try:
                    msg = q.get(timeout=15)
                except queue.Empty:
                    msg = b": ping\n\n"
                self.wfile.write(msg)
                self.wfile.flush()
        except (ConnectionError, OSError):
            pass
        finally:
            W.subs.remove(q)

    def agent_wait(self, timeout):
        with W.lock:
            W.agent_poll = time.time()
            end = time.time() + timeout
            while not W.wake_events(W.agent_seen) and time.time() < end:
                W.agent_cv.wait(max(0.1, end - time.time()))
                W.agent_poll = time.time()
            evs = W.wake_events(W.agent_seen)
        W.push("status", W.status())
        self.send_json(dict(events=evs, status=W.status()))

    def do_POST(self):
        if self.headers.get("X-PitWall") != "1":
            return self.send_error(403)
        body = json.loads(self.rfile.read(int(self.headers.get("Content-Length", 0)) or 0) or b"{}")
        path = self.path
        if path == "/api/human":
            return self.send_json(human(body))
        if path == "/api/agent":
            return self.send_json(agent(body))
        if path == "/api/drive":
            return self.send_json(drive(body))
        if path == "/api/stop":
            return self.send_json(bt_stop(body.get("source", "page")))
        if path == "/api/agent/ack":
            with W.lock:
                W.agent_seen = max(W.agent_seen, int(body["upto"]))
                json.dump(dict(seen=W.agent_seen), open(os.path.join(W.dir, "agent.json"), "w"))
            W.push("status", W.status())
            return self.send_json(dict(ok=True))
        self.send_error(404)


# Laptop stop (showcase 2026-12-10): the firmware (main.cpp BT_STOP_PACKET, from build f0f38cf7) takes
# 0x0E 'STOP' as an automatic disarm in any mode: safety brake latched, chair to DISARM. Sent 6 times over
# ~0.3 s because the radio drops frames. Older builds ignore it (the remote handler drops unknown ids).
BT_STOP = b"\x00" + tune_remote.cobs_encode(b"\x0eSTOP")
BT_STOP_TIMES, BT_STOP_GAP_S = 6, 0.06


_STOP_LOCK = threading.Lock()
_last_stop = dict(at=0.0, result=None)


def bt_stop(source):
    # One middle-click can arrive twice (the booth page and stop_hotkey.py both see it): a second request within
    # 0.8 s of the last gets that result instead of a second send and a second history line.
    with _STOP_LOCK:
        if _last_stop["result"] and time.time() - _last_stop["at"] < 0.8:
            return dict(_last_stop["result"], duplicate=True)
        r = _bt_stop(source)
        _last_stop.update(at=time.time(), result=r)
        return r


def _bt_stop(source):
    t0 = time.time()
    mode0 = W.mode                                   # the mode when pressed (it is DISARM by the time we log)
    link_age = t0 - W.live_at if W.live_at else None
    sent, err = 0, ""
    if FAKE:
        sent = BT_STOP_TIMES
    else:
        link = None
        try:
            link = tune_remote.BridgeLink(timeout=1.0)
            for i in range(BT_STOP_TIMES):
                link.send(BT_STOP)
                sent += 1
                if i < BT_STOP_TIMES - 1:
                    time.sleep(BT_STOP_GAP_S)
        except (OSError, ConnectionError) as ex:
            err = f"{type(ex).__name__}: {ex}"
        finally:
            if link:
                link.close()
    ms = int((time.time() - t0) * 1000)
    # The bridge takes the bytes even when the radio link is down, so "sent" alone proves nothing: only call
    # it a success if chair data was arriving when it was pressed (the same link carries the stop).
    linked = link_age is not None and link_age < 2.5
    if sent and not linked:
        err = ("no data from the chair for " + (f"{link_age:.0f} s" if link_age else "this whole session") +
               ": the Bluetooth link is down, the stop did not reach it")
    ok = sent > 0 and linked
    text = (f"STOP sent from the {source} ({sent}x in {ms} ms, chair was in {mode0})" if ok else
            f"STOP NOT delivered from the {source}: {err or 'no bridge (is the tap running?)'}")
    print(now_iso(), text, flush=True)
    W.add("human", "stop", text=text, data=dict(sent=sent, ok=ok, error=err, mode=mode0))
    return dict(ok=ok, sent=sent, error=err)


def human(b):
    """Every button on the page lands here, and every one is written to the history first."""
    k = b.get("kind")
    if k == "note":
        return dict(event=W.add("human", "note", text=b.get("text", ""), data=dict(tags=b.get("tags", []))))
    if k == "mark":
        return dict(event=W.add("human", "mark", text=b.get("tag", "mark"), data=dict(tag=b.get("tag"))))
    if k == "send":
        pending = [e for e in W.events if e["id"] > max([x["id"] for x in W.events if x["kind"] == "send"] or [0])
                   and e["kind"] in ("note", "mark")]
        return dict(event=W.add("human", "send", text=b.get("text", ""),
                                data=dict(notes=len([e for e in pending if e["kind"] == "note"]),
                                          marks=len([e for e in pending if e["kind"] == "mark"]))))
    if k == "ride":
        if W.ride:
            n = W.ride["n"]
            return dict(event=W.add("human", "ride", text=f"Ride {n} ended", data=dict(n=n, state="end")))
        n = 1 + max([e["data"]["n"] for e in W.events if e["kind"] == "ride"] or [0])
        return dict(event=W.add("human", "ride", text=f"Ride {n} started" + (f" ({W.rider})" if W.rider else ""),
                                data=dict(n=n, state="start", rider=W.rider)))
    if k == "rider":
        return dict(event=W.add("human", "rider", text=f"Rider is now {b['name']}", data=dict(name=b["name"])))
    if k == "apply":
        p = W.proposals.get(str(b.get("pid")))
        if not p or (p["source"] != "library" and p["status"] not in ("open", "failed", "staged")):
            return dict(error="That card is not open any more.")
        flash = b.get("flash", True)
        verb = "Set over Bluetooth" if p["action"]["type"] == "settings" else "Flash" if flash else "Stage"
        if W.job:
            return dict(error=f"Busy: {W.job['title']}")
        W.add("human", "apply", text=f"{verb}: {p['title']}" + ("" if flash else " (stage only)"),
              data=dict(pid=p["pid"], action=p["action"], flash=flash))
        run_job(f"{verb}: {p['title']}", job_for(p, flash), pid=p["pid"])
        return dict(ok=True)
    if k == "flash":
        if W.job:
            return dict(error=f"Busy: {W.job['title']}")
        st = W.status()["staged"]
        W.add("human", "flash", text=f"Flash the staged build {st['expect']}: {st['what']}", data=st)
        run_job(f"Flash {st['expect']}", lambda: do_flash(st["what"]))
        return dict(ok=True)
    if k == "pull":
        W.add("human", "pull", text="Pull the SD card over USB")
        return dict(ok=run_job("Pull SD card", job_pull))
    if k == "btpull":
        everything = bool(b.get("all"))
        W.add("human", "btpull", text="Pull the whole ride log over Bluetooth" if everything else
              "Pull the marked moments of the ride log over Bluetooth")
        return dict(ok=run_job("Pull ride (BT)", lambda: job_bt_pull(everything)))
    if k == "tap":
        W.add("human", "tap", text="Connect Bluetooth live data")
        return dict(ok=run_job("Connect Bluetooth", job_tap))
    if k.startswith("tune-") or k == "fit-turn":
        r = tune_action(k, b)
        W.push("tune", W.tune.status())
        return r
    return dict(error="unknown " + str(k))


def tune_action(k, b):
    """The Tune panel's buttons. The engine writes its own history events (who=tuner)."""
    t = W.tune
    rider = b.get("rider") or W.rider
    if k == "tune-start":
        if not rider:
            return dict(error="Pick the rider first (top bar).")
        err = t.start(rider, b.get("key"), b.get("mode", "propose"), b.get("start_from", "zero"))
    elif k == "tune-stop":
        err = t.stop(revert=bool(b.get("revert", True)))
    elif k == "tune-mode":
        err = t.set_mode(b.get("mode"))
    elif k == "tune-save":
        err = t.save(rider, bool(b.get("force")))
    elif k == "tune-profile-revert":
        err = t.revert_profile(rider) if rider else "pick a rider"
    elif k == "tune-reapply":
        err = t.reapply(rider) if rider else "pick a rider"
    elif k == "tune-dismiss":
        t.banner_dismissed = True
        t.reboot = None
        err = None
    elif k == "tune-still":
        err = t.start_still(W.mode)
    elif k == "fit-turn":
        src = "sd" if b.get("source") == "sd" else "live"
        W.add("human", "press", text=f"Fit turn from {'the newest SD log' if src == 'sd' else 'this ride'}")
        job_fit_turn(src)
        err = None
    else:
        err = "unknown " + k
    return dict(error=err) if err else dict(ok=True)


def agent(b):
    k = b.get("kind")
    if k == "say":
        return dict(event=W.add("agent", "say", text=b["text"], data=dict(title=b.get("title", ""))))
    if k == "propose":
        need = [f for f in ("title", "change", "gameplay", "watch", "action") if not b.get(f)]
        if need:
            return dict(error="a card needs " + ", ".join(need) + ": the team must see what it does and how it "
                              "should feel in the game")
        data = {f: b.get(f, "") for f in ("title", "change", "gameplay", "watch", "undo", "risk", "action")}
        return dict(event=W.add("agent", "propose", text=b["title"], data=data))
    if k == "withdraw":
        return dict(event=W.add("agent", "withdraw", text=b.get("why", "withdrawn"), data=dict(pid=str(b["pid"]))))
    return dict(error="unknown " + str(k))


def serve(port):
    global W
    if sys.stdout is None or "pythonw" in sys.executable.lower():
        log = open(os.path.join(ROOT, "logs", "pitwall", "server.log"), "a", encoding="utf-8", buffering=1)
        sys.stdout = sys.stderr = log
    W = Wall()
    loops = (tail_live, watch_usb, tune_loop) + ((booth_loop,) if BOOTH else ())
    for fn in loops:
        threading.Thread(target=fn, daemon=True).start()
    srv = ThreadingHTTPServer(("127.0.0.1", port), Handler)
    srv.daemon_threads = True
    print(now_iso(), f"Pit Wall on http://127.0.0.1:{port}  history {W.path}"
          + (f"  booth autopilot on (auto-pull {'on' if BOOTH_PULL else 'off'})" if BOOTH else ""), flush=True)
    srv.serve_forever()


# ===================================================================== the agent's side (CLI)

def call(path, body=None, timeout=10):
    req = urllib.request.Request(f"http://127.0.0.1:{PORT}{path}", method="POST" if body is not None else "GET",
                                 data=json.dumps(body).encode() if body is not None else None,
                                 headers={"X-PitWall": "1", "Content-Type": "application/json"})
    with urllib.request.urlopen(req, timeout=timeout) as r:
        return json.loads(r.read())


def up(open_browser=True, booth=False, no_pull=False):
    page = "/booth" if booth else ""
    try:
        r = call("/api/ping", timeout=2)
        print(f"Pit Wall is already running: http://127.0.0.1:{PORT}{page}")
        if booth and not r.get("booth"):
            print("  ...but without --booth (no autopilot). Run `pitwall.py down`, then `up --booth` again.")
    except (urllib.error.URLError, OSError):
        os.makedirs(os.path.join(ROOT, "logs", "pitwall"), exist_ok=True)
        pyw = os.path.join(os.path.dirname(PY), "pythonw.exe")
        exe = pyw if os.path.exists(pyw) else PY
        cmdline = f'"{exe}" -X utf8 "{os.path.abspath(__file__)}" --port {PORT} serve' + (" --booth" if booth else "") + (" --no-pull" if no_pull else "")
        # Started through WMI so it is not a child of this shell: T3 stops an agent's own
        # processes when its turn ends (found 2026-12-09), and the page must outlive turns.
        ps = ("$r = Invoke-CimMethod -ClassName Win32_Process -MethodName Create -Arguments "
              f"@{{CommandLine='{cmdline}'; CurrentDirectory='{ROOT}'}}; $r.ReturnValue")
        subprocess.run(["powershell", "-NoProfile", "-Command", ps], capture_output=True, text=True, timeout=30)
        for _ in range(40):
            time.sleep(0.25)
            try:
                call("/api/ping", timeout=1)
                break
            except (urllib.error.URLError, OSError):
                pass
        else:
            print("Pit Wall did not start. See logs\\pitwall\\server.log")
            return 1
        print(f"Pit Wall started: http://127.0.0.1:{PORT}{page}")
    if open_browser:
        os.startfile(f"http://127.0.0.1:{PORT}{page}")
    print("Agent: now arm Monitor with `python -X utf8 tools\\pitwall\\pitwall.py watch` (re-arm when it expires).")
    return 0


def line_for(e):
    t = e["ts"][11:19]
    cm = f" chair_ms={e['chair_ms']}" if e.get("chair_ms") is not None else ""
    head = f"[pitwall #{e['id']} {t}{cm}{' ride ' + str(e['ride']) if e.get('ride') else ''}]"
    k = e["kind"]
    if k == "send":
        d = e["data"]
        return (f"{head} TEAM SENT: \"{e['text']}\" (+{d.get('notes', 0)} notes, {d.get('marks', 0)} marks). "
                f"Read it all: pitwall.py context {e['id']}. Then answer with say/propose.")
    if k in ("apply", "flash"):
        return f"{head} TEAM PRESSED: {e['text']}. Say in plain words what this changes and what to feel."
    if k == "result":
        return f"{head} RESULT: {e['text']}"
    if k == "autoapply":
        return f"{head} AUTO-TUNE WROTE: {e['text']}. Say in one line what the rider should feel."
    if k == "drive":
        return f"{head} REMOTE RUN: {e['text']}"
    return f"{head} {e['who'].upper()} {k}: {e['text']}"


def watch():
    """For Monitor: block on the page, print one line per thing the agent must know, forever."""
    print(f"[pitwall] listening on http://127.0.0.1:{PORT}", flush=True)
    fails = 0
    while True:
        try:
            r = call("/api/agent/wait?timeout=25", timeout=40)
            fails = 0
        except (urllib.error.URLError, OSError) as ex:
            fails += 1
            if fails in (1, 20):
                print(f"[pitwall] page server not answering ({ex}); run pitwall.py up", flush=True)
            time.sleep(3)
            continue
        if r["events"]:
            for e in r["events"]:
                print(line_for(e), flush=True)
            call("/api/agent/ack", dict(upto=r["events"][-1]["id"]))


def show_context(send_id):
    b = call("/api/context" + (f"?id={send_id}" if send_id else ""))
    s = b["status"]
    print(f"Chair build {s['stamp']}, staged {s['staged']['expect']} ({s['staged']['what']}), rider {s['rider']}, "
          f"Bluetooth {'live ' + str(s['rate']) + ' Hz' if s['live'] else 'off'}, USB {'in' if s['usb'] else 'out'}")
    if b["send"]:
        print(f"Send #{b['send']['id']} at {b['send']['ts']}: \"{b['send']['text']}\"")
    print(f"Everything since send #{b['since']}:")
    for e in b["events"]:
        cm = e["chair_ms"] if e["chair_ms"] is not None else "-"
        print(f"  #{e['id']} {e['ts'][11:23]} chair_ms={cm} ride={e['ride'] or '-'} {e['who']}/{e['kind']}: "
              f"{e['text']}")
    print("Data: live Bluetooth rows", b["files"]["live"], "(column time_ms = chair_ms above);",
          "SD logs", b["files"]["sd"], "(pulled on every flash; same chair clock in time_ms).")


def replay(src, out, start=None, end=None, speed=1.0, mode=None, loop=False):
    """Write a ride log into `out` as the tap would, at real speed, with the laptop
    clock rewritten to now (so the page and the fits see it as live). src: a live CSV,
    an SD log (.BIN), or sim:KIND[:comp] for autotune's simulated reps. mode: force the
    mode column (e.g. REMOTE, to rehearse the sit-still run)."""
    from autotune import sim as tune_sim
    if src.startswith("sim:still"):
        # rehearse the REMOTE run: 20 s standing (time to unlock and hold), the script, 5 s
        preset = src.split(":")[2] if src.count(":") > 1 else "default"
        lines = tune_sim.simulate_still(tune_remote.Script.build(preset), lead_s=20.0, tail_s=5.0)
    elif src.startswith("sim:"):
        parts = src.split(":")
        kind = parts[1]
        comp = float(parts[2]) if len(parts) > 2 else 0.0
        c = {"turn": (0.2, 0.2, comp), "brake": (comp, 0.2, 0.2), "launch": (0.2, comp, 0.2)}.get(kind, (0.2, 0.2, 0.2))
        lines = tune_sim.simulate(kind, comp=c, reps=12, drop=0.25)
    elif src.lower().endswith(".bin"):
        import sd_decode
        lines = list(sd_decode.tap_lines(sd_decode.read(src), os.path.basename(src)))
    else:
        with open(src, encoding="utf-8", errors="replace") as f:
            lines = [l.rstrip("\n") for l in f]
    head, body = lines[0], lines[1:]

    def clock(l):
        try:
            h, m, x = l.split(",", 1)[0].split(":")
            return int(h) * 3600 + int(m) * 60 + float(x)
        except ValueError:
            return None
    lo = parse_hms(start) if start else None
    hi = parse_hms(end) if end else None
    body = [l for l in body if clock(l) is not None and (lo is None or clock(l) >= lo) and (hi is None or clock(l) <= hi)]
    if not body:
        print("nothing to replay in that window")
        return 1
    print(f"replaying {len(body)} lines from {src} into {out} at {speed}x (Ctrl+C stops)", flush=True)
    while True:
        with open(out, "w", encoding="utf-8", newline="\n", buffering=1) as f:
            f.write(head + "\n")
            t0, w0 = clock(body[0]), time.time()
            for l in body:
                due = w0 + (clock(l) - t0) / speed
                while time.time() < due:
                    time.sleep(max(0.0, min(0.02, due - time.time())))
                rest = l.split(",", 1)[1]
                if mode and rest.split(",", 1)[0].isdigit() and rest.rsplit(",", 1)[-1].strip() in \
                        ("LEAN", "DISARM", "REMOTE", "ASSIST"):
                    rest = rest.rsplit(",", 1)[0] + "," + mode
                now = time.time()
                f.write(time.strftime("%H:%M:%S", time.localtime(now)) + f".{int(now * 1000) % 1000:03d}," + rest + "\n")
        if not loop:
            return 0


def parse_hms(text):
    parts = [float(p) for p in text.split(":")]
    while len(parts) < 3:
        parts.append(0.0)
    return parts[0] * 3600 + parts[1] * 60 + parts[2]


def main():
    global PORT, BOOTH, BOOTH_PULL
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0], epilog=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--port", type=int, default=PORT)
    sub = ap.add_subparsers(dest="cmd", required=True)
    p = sub.add_parser("serve")
    p.add_argument("--booth", action="store_true", help="the public booth screen's autopilot (page: /booth)")
    p.add_argument("--no-pull", action="store_true", help="booth: no automatic Bluetooth ride pull after rides")
    p = sub.add_parser("up")
    p.add_argument("--no-open", action="store_true")
    p.add_argument("--booth", action="store_true", help="start with the booth autopilot and open /booth")
    p.add_argument("--no-pull", action="store_true", help="booth: no automatic Bluetooth ride pull after rides")
    sub.add_parser("watch")
    sub.add_parser("status")
    sub.add_parser("down")
    p = sub.add_parser("context")
    p.add_argument("id", nargs="?", type=int)
    p = sub.add_parser("say")
    p.add_argument("text")
    p.add_argument("--title", default="")
    p = sub.add_parser("propose")
    for f in ("title", "change", "gameplay", "watch"):
        p.add_argument("--" + f, required=True)
    p.add_argument("--undo", default="")
    p.add_argument("--risk", default="")
    p.add_argument("--build", help="an option name from options_select.py list, e.g. D+C")
    p.add_argument("--flash", nargs=2, metavar=("DIR", "STAMP"), help="a firmware folder and the stamp it builds")
    p.add_argument("--set", action="append", default=[], metavar="NAME=VALUE", help="a setting over Bluetooth")
    p.add_argument("--save", action="store_true", help="save the settings to EEPROM after setting them")
    p = sub.add_parser("withdraw")
    p.add_argument("pid")
    p.add_argument("--why", default="withdrawn")
    p = sub.add_parser("events")
    p.add_argument("--last", type=int, default=40)
    p.add_argument("--json", action="store_true")
    p = sub.add_parser("replay", help="replay a log into a CSV at real speed (testing: point PITWALL_LIVE at OUT)")
    p.add_argument("src", help="live CSV, SD .BIN, sim:turn[:comp] / sim:brake / sim:launch / sim:spin, or "
                                "sim:still[:parker] (a REMOTE sit-still run, to rehearse the drive panel)")
    p.add_argument("out")
    p.add_argument("--from", dest="start")
    p.add_argument("--to", dest="end")
    p.add_argument("--speed", type=float, default=1.0)
    p.add_argument("--mode", help="force the mode column, e.g. REMOTE")
    p.add_argument("--loop", action="store_true")
    a = ap.parse_args()
    PORT = a.port
    if a.cmd == "replay":
        return replay(a.src, a.out, a.start, a.end, a.speed, a.mode, a.loop)
    if a.cmd == "serve":
        BOOTH = BOOTH or a.booth
        BOOTH_PULL = BOOTH_PULL and not a.no_pull
        return serve(PORT)
    if a.cmd == "up":
        return up(not a.no_open, a.booth, a.no_pull)
    if a.cmd == "watch":
        return watch()
    if a.cmd == "down":
        subprocess.run(["powershell", "-NoProfile", "-Command",
                        "Get-CimInstance Win32_Process | Where-Object { $_.Name -like 'python*' -and "
                        f"$_.CommandLine -like '*pitwall.py*--port {PORT} serve*' }} "
                        "| ForEach-Object { Stop-Process -Id $_.ProcessId -Force }"], timeout=30)
        print("Pit Wall stopped (the history file stays).")
        return 0
    if a.cmd == "status":
        print(json.dumps(call("/api/state")["status"], indent=1))
        return 0
    if a.cmd == "context":
        return show_context(a.id)
    if a.cmd == "events":
        evs = call(f"/api/events?last={a.last}")
        for e in evs:
            print(json.dumps(e, ensure_ascii=False) if a.json else line_for(e))
        return 0
    if a.cmd == "say":
        r = call("/api/agent", dict(kind="say", text=a.text, title=a.title))
    elif a.cmd == "withdraw":
        r = call("/api/agent", dict(kind="withdraw", pid=a.pid, why=a.why))
    else:
        if a.build:
            action = dict(type="build", option=a.build)
        elif a.flash:
            action = dict(type="flash", dir=a.flash[0], expect=a.flash[1].lower())
        elif a.set:
            sets = []
            for s in a.set:
                name, _, value = s.rpartition("=")
                sets.append(dict(name=name.strip(), value=float(value)))
            action = dict(type="settings", sets=sets, save=a.save)
        else:
            raise SystemExit("propose needs --build, --flash or --set")
        r = call("/api/agent", dict(kind="propose", title=a.title, change=a.change, gameplay=a.gameplay,
                                    watch=a.watch, undo=a.undo, risk=a.risk, action=action))
    if r.get("error"):
        print("REFUSED:", r["error"])
        return 1
    print(f"posted #{r['event']['id']}")
    return 0


if __name__ == "__main__":
    sys.exit(main() or 0)
