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

History: logs\pitwall\<date>\events.jsonl in the main checkout (local, never edited,
only appended). Builds for the library: tools\pitwall\builds.json.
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
import urllib.request
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

HERE = os.path.dirname(os.path.abspath(__file__))
TOOLS = os.path.dirname(HERE)
ROOT = os.path.dirname(TOOLS)  # wheelchair-firmware in the main checkout
PAGE = os.path.join(HERE, "page")
PORT = 7788
# The folder the option builds come from (branch charles/options-integrated, 2026-12-09).
# Override with PITWALL_WORK if the worktree moves.
WORK = os.environ.get("PITWALL_WORK") or (
    "C:/Users/CharlesFriley/.t3/worktrees/LEAN-Codebase/t3-e17e7435-f0dc3423aed06bcd/wheelchair-firmware")
LIVE = os.environ.get("PITWALL_LIVE") or os.path.join(ROOT, "logs", "live", "current.csv")
SD_DIR = os.path.join(ROOT, "logs", "sd")
FLASH_TARGET = os.path.join(TOOLS, "flash_target.json")
PY = sys.executable.replace("pythonw.exe", "python.exe")
NO_WINDOW = getattr(subprocess, "CREATE_NO_WINDOW", 0)

# Kinds that wake the agent at once. Notes and marks wait for the team's Send, and
# go with it; everything that changes the chair or ends a ride wakes it.
WAKE = {"send", "apply", "flash", "tap", "pull", "ride", "result", "fault", "stamp", "rider", "hello"}
LIVE_KEYS = ["time_ms", "F", "B", "L", "R", "total", "speed", "turn", "leftTargetRPM", "rightTargetRPM",
             "leftSmoothedRPM", "rightSmoothedRPM", "leftActualRPM", "rightActualRPM",
             "leftBoostCurrent", "rightBoostCurrent", "stopped", "mode"]


def now_iso():
    return dt.datetime.now().isoformat(timespec="milliseconds")


# ===================================================================== the server

class Wall:
    def __init__(self):
        day = dt.date.today().isoformat()
        self.dir = os.path.join(os.environ.get("PITWALL_HOME") or os.path.join(ROOT, "logs", "pitwall"), day)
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
        self._load()
        self.library = self._library()
        for b in self.library:
            self.proposals[b["pid"]] = b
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
            p.update(pid=str(e["id"]), source="agent", status="open", at=e["id"])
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
        return sorted(self.proposals.values(), key=lambda p: (p["source"] != "agent", -int(p.get("at", 0))))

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
                    agent=time.time() - self.agent_poll < 45, agent_seen=self.agent_seen,
                    job=self.job and dict(title=self.job["title"], lines=self.job["lines"][-6:]),
                    ride=self.ride, rider=self.rider, chair_ms=self.chair_ms if alive else None)

    def snapshot(self):
        with self.lock:
            return dict(events=self.events[-600:], proposals=self.proposal_list(), status=self.status(),
                        header=LIVE_KEYS, live=list(self.live)[-20 * 30:])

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
                header = f.readline().strip().split(",")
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
            parts = line.split(",")
            if len(parts) < 2:
                continue
            if parts[1].strip().isdigit() and len(parts) == len(header):
                d = dict(zip(header, parts))
                row = []
                for k in LIVE_KEYS:
                    v = d.get(k, "")
                    try:
                        row.append(float(v) if k != "mode" else v.strip())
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
    m = re.match(r"DBG BOOT stamp=([0-9a-f]+)", text)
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
        def fn():
            if time.time() - W.live_at > 3:
                return "failed", "no Bluetooth data: connect Bluetooth first (and the chair must be in DISARM)"
            cfg = os.path.join(TOOLS, "chair_config.py")
            report = []
            for s in a["sets"]:
                code, lines = stream([PY, "-X", "utf8", cfg, "set", s["name"], str(s["value"])], ROOT)
                code2, got = stream([PY, "-X", "utf8", cfg, "get", s["name"], "--json"], ROOT)
                try:
                    val = json.loads(got[-1]).get("value")
                except (ValueError, IndexError, AttributeError):
                    val = None
                ok = val is not None and abs(float(val) - float(s["value"])) < 1e-3 * max(1, abs(float(s["value"])))
                report.append(f"{s['name']}={val} ({'confirmed' if ok else 'NOT confirmed'})")
                if not ok:
                    return "failed", "; ".join(report) + ". " + " ".join(lines[-2:])
            if a.get("save"):
                code, lines = stream([PY, "-X", "utf8", cfg, "save"], ROOT)
                report.append("saved" if code == 0 else "save FAILED")
            return "applied", "; ".join(report) + " (read back over Bluetooth)"
        return fn
    raise ValueError("unknown action " + a["type"])


def job_pull():
    tool = os.path.join(WORK, "tools", "sd_pull.py")
    code, lines = stream([PY, "-X", "utf8", tool, "--dir", SD_DIR], ROOT)
    return ("applied" if code == 0 else "failed"), (lines[-1] if lines else "no output")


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
        if path in ("/app.js", "/app.css"):
            return self.file(path[1:], "text/javascript" if path.endswith("js") else "text/css")
        if path == "/api/ping":
            return self.send_json(dict(ok=True, history=W.path))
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
        if path == "/api/agent/ack":
            with W.lock:
                W.agent_seen = max(W.agent_seen, int(body["upto"]))
                json.dump(dict(seen=W.agent_seen), open(os.path.join(W.dir, "agent.json"), "w"))
            W.push("status", W.status())
            return self.send_json(dict(ok=True))
        self.send_error(404)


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
        if not p or (p["source"] == "agent" and p["status"] not in ("open", "failed", "staged")):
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
    if k == "tap":
        W.add("human", "tap", text="Connect Bluetooth live data")
        return dict(ok=run_job("Connect Bluetooth", job_tap))
    return dict(error="unknown " + str(k))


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
    for fn in (tail_live, watch_usb):
        threading.Thread(target=fn, daemon=True).start()
    srv = ThreadingHTTPServer(("127.0.0.1", port), Handler)
    srv.daemon_threads = True
    print(now_iso(), f"Pit Wall on http://127.0.0.1:{port}  history {W.path}", flush=True)
    srv.serve_forever()


# ===================================================================== the agent's side (CLI)

def call(path, body=None, timeout=10):
    req = urllib.request.Request(f"http://127.0.0.1:{PORT}{path}", method="POST" if body is not None else "GET",
                                 data=json.dumps(body).encode() if body is not None else None,
                                 headers={"X-PitWall": "1", "Content-Type": "application/json"})
    with urllib.request.urlopen(req, timeout=timeout) as r:
        return json.loads(r.read())


def up(open_browser=True):
    try:
        call("/api/ping", timeout=2)
        print(f"Pit Wall is already running: http://127.0.0.1:{PORT}")
    except (urllib.error.URLError, OSError):
        os.makedirs(os.path.join(ROOT, "logs", "pitwall"), exist_ok=True)
        pyw = os.path.join(os.path.dirname(PY), "pythonw.exe")
        exe = pyw if os.path.exists(pyw) else PY
        cmdline = f'"{exe}" -X utf8 "{os.path.abspath(__file__)}" --port {PORT} serve'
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
        print(f"Pit Wall started: http://127.0.0.1:{PORT}")
    if open_browser:
        os.startfile(f"http://127.0.0.1:{PORT}")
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


def main():
    global PORT
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0], epilog=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--port", type=int, default=PORT)
    sub = ap.add_subparsers(dest="cmd", required=True)
    sub.add_parser("serve")
    p = sub.add_parser("up")
    p.add_argument("--no-open", action="store_true")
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
    a = ap.parse_args()
    PORT = a.port
    if a.cmd == "serve":
        return serve(PORT)
    if a.cmd == "up":
        return up(not a.no_open)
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
