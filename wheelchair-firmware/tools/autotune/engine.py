"""A live tuning session: what the Pit Wall Tune panel runs.

Fed every line the tap writes (feed()), polled about once a second (poll()). It finds
the reps of the chosen move in the last minute of data, scores each complete one with
the value that was in force during it, asks the search for the next value, and either
puts a change card up (Propose mode: a person taps apply) or applies it at once
(Auto mode: only between reps, inside every cap). It never talks to the chair itself:
the host (pitwall.py) passes in hooks that write settings (with read-back) and add
history events.

It also keeps what the chair says is in force (DBG SET lines, when the build prints
them) and notices restarts (DBG SET why=boot, a DBG BOOT with a small uptime, or the
chair's clock going backwards), so the page can offer to put the rider's profile back.
"""

import collections
import re
import threading
import time

from . import gains as G
from . import reps as R
from .search import Search, StepRefused, check_step

BUFFER_S = 70           # seconds of lines kept for rep finding
SETTLE_MS = 500         # a rep must start this long after the new value was confirmed
STILL_S = 10.0          # the noise-floor measurement: sit still in DISARM

MOVE_TEXT = {
    "turn": "roll, lean {side} to your mark, hold 8 s, then sit up",
    "brake": "roll at the knob's speed, lean back to your mark and hold until you stop",
    "launch": "from a standstill, lean forward to your mark, hold 4 s, then sit up and coast",
    "spin": "pivot 180° {side} on the spot, then sit up",
}
BOOT_LINE = re.compile(r"DBG BOOT stamp=([0-9a-f]+).*?\bup=(\d+)")


class Engine:
    def __init__(self, hooks, profiles, now=time.time):
        """hooks: event(kind, text, data) -> event; apply(sets, title, on_done) -> error
        or None (sets: [{"name":, "value":}]; on_done(ok, summary) when read back);
        card(title, change, gameplay, watch, undo, sets) -> pid; withdraw(pid, why);
        d_build() -> True/False/None; rider() -> name or None; job_busy() -> bool."""
        self.h = hooks
        self.profiles = profiles
        self.now = now
        self.lock = threading.RLock()
        self.header = None
        self.lines = collections.deque()
        self.last_chair_ms = None
        self.in_force = {}               # setting name -> value, from DBG SET or confirmed writes
        self.in_force_src = {}           # name -> "chair" | "written"
        self.set_line = None             # the last DBG SET, parsed
        self.d_flag = None               # DBG SET d=
        self.reboot = None               # {"at":, "why":} since the last profile apply
        self.banner_dismissed = None
        self.sway = None                 # the rider's sway sitting still, inches
        self.still = None                # {"until":, "from_ms":} while measuring
        self.fit = None                  # the last fit result for the page
        self.s = None                    # the session
        self.changed = True

    # ------------------------------------------------------------ input
    def feed(self, line):
        """One raw line of the tap CSV ('HH:MM:SS.mmm,...'), or the header."""
        with self.lock:
            if self.header is None or line.startswith("host_time,"):
                if line.startswith("host_time,"):
                    self.header = line
                return
            stamp, _, rest = line.partition(",")
            t = time.time()
            self.lines.append((t, line))
            while self.lines and t - self.lines[0][0] > BUFFER_S:
                self.lines.popleft()
            first = rest.split(",", 1)[0]
            # Only full rows: Bluetooth clips rows, and a clipped row whose first field
            # lost digits read as a clock restart (false re-apply banner, 12/09).
            if first.isdigit() and rest.count(",") == self.header.count(",") - 1:
                ms = int(first)
                if self.last_chair_ms is not None and ms < self.last_chair_ms - 5000 and ms < 120000:
                    self._rebooted("the chair's clock restarted")
                self.last_chair_ms = ms
            elif rest.startswith("DBG SET "):
                p = G.parse_set_line(rest)
                if p:
                    self.set_line = p
                    if p["d"] is not None:
                        self.d_flag = p["d"]
                    for k, v in p["values"].items():
                        self.in_force[k] = v
                        self.in_force_src[k] = "chair"
                    if p["why"] == "boot":
                        self._rebooted("the chair restarted (DBG SET at boot)")
                    self.changed = True
            elif rest.startswith("DBG BOOT"):
                m = BOOT_LINE.search(rest)
                if m and int(m.group(2)) < 60:
                    self._rebooted(f"the chair restarted (build {m.group(1)}, up {m.group(2)} s)")

    def _rebooted(self, why):
        if self.reboot and time.time() - self.reboot["t"] < 60:
            return
        self.reboot = dict(t=time.time(), why=why)
        self.banner_dismissed = None
        # what was written is gone on a restart unless the chair says otherwise
        for k, src in list(self.in_force_src.items()):
            if src == "written":
                del self.in_force[k]
                del self.in_force_src[k]
        self.h["event"]("chairnote", why.capitalize() + ". Settings 123 and 125 may be back at their defaults: "
                        "re-apply the rider's profile from the Tune panel.", dict(reboot=True))
        self.changed = True

    def tracks(self, since_ms=None):
        with self.lock:
            if not self.header:
                return []
            lines = [self.header] + [l for _, l in self.lines]
        T = R.tracks_from_lines(lines)
        return T

    # ------------------------------------------------------------ builds and values
    def d_build(self):
        if self.d_flag is not None:
            return self.d_flag
        return self.h["d_build"]()

    def gain_list(self):
        d = self.d_build()
        return [dict(g, visible=g["d"] == bool(d)) for g in sorted(G.GAINS, key=lambda g: g["order"])]

    def value_now(self, name):
        return self.in_force.get(name)

    # ------------------------------------------------------------ the session
    def start(self, rider, key, mode, start_from="zero"):
        with self.lock:
            if self.s and self.s["state"] not in ("finished", "stopped"):
                return "A session is running: stop it first."
            if key not in G.BY_KEY:
                return "unknown gain " + str(key)
            g = G.BY_KEY[key]
            d = self.d_build()
            if g["d"] != bool(d):
                return (f"{g['name']} is an Option D setting and this chair is not running D." if g["d"] else
                        f"{g['name']} is ignored by Option D, which this chair is running. Pick a D gain.")
            if mode not in ("propose", "auto"):
                return "mode must be propose or auto"
            saved = self.profiles.current(rider).get(g["name"]) if rider else None
            if start_from == "saved" and saved is not None:
                start = saved
            elif start_from == "current" and self.value_now(g["name"]) is not None:
                start = self.value_now(g["name"])
            else:
                start = g["start"]
            before = self.value_now(g["name"])
            self.s = dict(rider=rider, key=key, g=g, mode=mode, search=Search(g, start), state="applying",
                          reps=[], scored=set(), confirmed_ms=None, before=before,
                          revert_to=before if before is not None else (saved if saved is not None else g["default"]),
                          pending=None, card=None, started=time.time(), start_from=start_from, msg="",
                          last_rep=None)
            self.h["event"]("tune", f"Auto-tune started: {g['name']} for {rider or 'no rider picked'}, {mode} mode, "
                            f"from {start:.3f}" + (f" (was {before:.3f})" if before is not None else ""),
                            dict(state="start", key=key, rider=rider, mode=mode, start=start, before=before))
            self._go_to(start, "the starting value", revert=True)
            self.changed = True
            return None

    def _go_to(self, value, why, revert=False):
        """Put `value` in force: a card (propose) or a write (auto). The session waits."""
        s = self.s
        g = s["g"]
        cur = self.value_now(g["name"])
        try:
            check_step(g, cur, value, revert=revert or cur is None)
        except StepRefused as ex:
            s["state"], s["msg"] = "stopped", f"Refused: {ex}"
            self.h["event"]("tune", "Auto-tune stopped: " + s["msg"], dict(state="stopped"))
            return
        if cur is not None and abs(cur - value) < 1e-6:
            s["state"] = "finished" if s.get("final") else "ready"
            s["confirmed_ms"] = self.last_chair_ms or 0
            s["msg"] = (s.get("msg", "") + " " if s.get("final") else "") + f"{g['label']} is already {value:.3f}."
            return
        s["pending"] = value
        s["state"] = "applying"
        sets = [dict(name=g["name"], value=round(value, 4))]
        if s["mode"] == "auto":
            title = f"Auto-tune: {g['label']} {cur if cur is not None else '?'} -> {value:.3f}"
            err = self.h["apply"](sets, title, lambda ok, summary: self.applied(value, ok, summary))
            if err:
                s["msg"] = f"Could not apply yet ({err}); will retry."
                s["retry"] = True
                s["retry_at"] = time.time() + 3
                return
            s["retry"] = False
            self.h["event"]("autoapply", f"{title} ({why})", dict(key=g["key"], value=value, before=cur, why=why,
                                                                   rep=len(s["reps"])))
        else:
            if s.get("card"):
                self.h["withdraw"](s["card"], "superseded by the next value")
            feel = self._feel(cur, value)
            s["card"] = self.h["card"](
                f"Tune {g['label']}: {value:.3f}" + (f" (rep {len(s['reps']) + 1})" if s["reps"] else " (start)"),
                f"{g['name']} {cur if cur is not None else '?'} -> {value:.3f}: {why}",
                feel, "Do the next rep exactly like the last one: same mark, same speed.",
                f"Stop/Revert on the Tune panel puts back {s['revert_to']:.3f}.", sets)

    def _feel(self, cur, value):
        g = self.s["g"]
        if cur is None or abs(value - cur) < 1e-6:
            return "No change in feel expected: this confirms the value."
        if value > cur:
            return f"A little more correction. {g['under']} should ease; watch for: {g['over']}"
        return f"A little less correction. {g['over']} should ease; watch for: {g['under']}"

    def applied(self, value, ok, summary):
        """The host calls this when a write it started has been read back (or failed)."""
        with self.lock:
            s = self.s
            self.changed = True
            if not s:
                return
            if ok:
                self.in_force[s["g"]["name"]] = value
                self.in_force_src[s["g"]["name"]] = "written"
            if s.get("reverting"):
                s["reverting"] = False
                s["msg"] = ("Reverted to " + f"{value:.3f}." if ok else "Revert FAILED: " + summary +
                            ". Set it by hand from the card or the dashboard.")
                return
            if s["state"] == "stopped":
                return
            if ok:
                s["pending"] = None
                s["confirmed_ms"] = self.last_chair_ms or 0
                if s.get("final"):
                    s["state"] = "finished"
                    s["msg"] = s.get("msg", "") + f" {s['g']['label']} is back at {value:.3f} (read back)."
                else:
                    s["state"] = "ready"
                    s["msg"] = f"{s['g']['label']} is now {value:.3f} (read back)."
            else:
                s["state"] = "applying"
                if s["mode"] == "auto":
                    s["retry"] = True
                    s["retry_at"] = time.time() + 10
                    s["msg"] = "The write failed: " + summary + " Retrying in a moment."
                else:
                    s["msg"] = ("The card's write failed: " + summary + " Tap it again once the chair is in DISARM "
                                "or LEAN with Bluetooth live.")
            self.changed = True

    def card_done(self, pid, status, sets):
        """A tuner card was applied (or failed) through the normal card path."""
        with self.lock:
            s = self.s
            if not s or s.get("card") != pid:
                return
            ok = status == "applied"
            s["card"] = None if ok else s["card"]
            for st in sets:
                if st["name"] == s["g"]["name"]:
                    self.applied(st["value"], ok, "(the reason is in the history).")

    def poll(self):
        """Find and score new reps; retry a failed auto write. Returns True if anything changed."""
        with self.lock:
            s = self.s
            if self.still and time.time() >= self.still["until"]:
                self._finish_still()
            if not s or s["state"] in ("finished", "stopped"):
                ch, self.changed = self.changed, False
                return ch
            if s["state"] == "applying" and s.get("retry") and s["mode"] == "auto" and not self.h["job_busy"]() \
                    and time.time() >= s.get("retry_at", 0):
                s["retry"] = False
                self._go_to(s["pending"], "retry", revert=True)
            if s["state"] != "ready" or s["confirmed_ms"] is None:
                ch, self.changed = self.changed, False
                return ch
            kind, g = s["g"]["move"], s["g"]
        T = self.tracks()
        if not T:
            return self._flush()
        t = T[-1]
        found = R.find(t, kind)
        hold = R.live_hold(t, kind)
        with self.lock:
            s = self.s
            if not s or s["state"] != "ready":
                return self._flush()
            s["holding"] = round(hold, 1)
            for rep in found:
                if rep["ms"] in s["scored"] or rep["ms"] < s["confirmed_ms"] + SETTLE_MS:
                    continue
                if rep["post_end"] >= t.n - 1:
                    continue      # not finished: the post window is still coming in
                s["scored"].add(rep["ms"])
                value = self.value_now(g["name"])
                sc = R.score(t, rep, g, value, self.sway)
                sc["n"] = len(s["reps"]) + 1
                decision = s["search"].update(sc)
                sc["decision"] = decision["why"]
                s["reps"].append(sc)
                s["last_rep"] = time.time()
                self.h["event"]("tunerep", self._rep_text(sc), dict(key=g["key"], **{
                    k: sc.get(k) for k in ("n", "value", "wobble", "residual", "body", "runaway", "hold_s", "ms",
                                           "speed", "decision")}))
                self._decide(decision)
                break     # one rep per poll: the next value must land before the next rep counts
            self.changed = True
            return self._flush()

    def _flush(self):
        ch, self.changed = self.changed, False
        return ch

    def _rep_text(self, sc):
        g = self.s["g"]
        head = f"Rep {sc['n']}" + (f" at {g['label']} {sc['value']:.3f}" if sc["value"] is not None else "")
        bits = []
        if sc.get("wobble") is not None:
            bits.append(f"rocking {sc['wobble'] * 100:.1f}")
        if sc.get("runaway"):
            bits.append("RUNAWAY: " + sc.get("runaway_why", ""))
        return head + (": " + ", ".join(bits) if bits else "") + ". " + (sc.get("decision") or "")

    def _decide(self, d):
        s = self.s
        g = s["g"]
        if d["status"] == "running":
            cur = self.value_now(g["name"])
            if cur is not None and abs(d["next"] - cur) < 1e-6:
                s["msg"] = d["why"]
                s["confirmed_ms"] = self.last_chair_ms or 0
                return
            self._go_to(d["next"], d["why"], revert=bool(d.get("revert")))
            return
        s["final"] = True
        s["msg"] = d["why"]
        self.h["event"]("tune", f"Auto-tune finished ({d['status']}): {d['why']}",
                        dict(state="finished", status=d["status"], key=g["key"], result=d["result"], value=d["value"]))
        cur = self.value_now(g["name"])
        if d["revert"] and d["value"] is not None and (cur is None or abs(cur - d["value"]) > 1e-6):
            # rolled back, or pinned at a cap: put the last good value in force (a card in
            # Propose mode, a write in Auto mode); the session ends when it is read back
            self._go_to(d["value"], "back to the last good value: " + d["why"], revert=True)
        else:
            s["state"] = "finished"

    def stop(self, revert=True):
        with self.lock:
            s = self.s
            if not s:
                return "no session"
            if s.get("card"):
                self.h["withdraw"](s["card"], "auto-tune stopped")
                s["card"] = None
            was = s["state"]
            s["state"] = "stopped"
            g = s["g"]
            if revert and s["revert_to"] is not None:
                cur = self.value_now(g["name"])
                s["msg"] = f"Stopped. Putting {g['label']} back to {s['revert_to']:.3f}."
                if cur is None or abs(cur - s["revert_to"]) > 1e-6:
                    s["reverting"] = True
                    err = self.h["apply"]([dict(name=g["name"], value=s["revert_to"])],
                                          f"Auto-tune STOP: {g['label']} back to {s['revert_to']:.3f}",
                                          lambda ok, summary: self.applied(s["revert_to"], ok, summary))
                    if err:
                        s["reverting"] = False
                        s["msg"] = f"Stopped, but could not revert yet: {err}. Press Revert again."
            else:
                s["msg"] = f"Stopped. {g['label']} stays at {self.value_now(g['name'])}."
            self.h["event"]("tune", f"Auto-tune stopped from the page (was {was}): {s['msg']}",
                            dict(state="stopped", revert=revert, key=g["key"]))
            self.changed = True
            return None

    def set_mode(self, mode):
        with self.lock:
            if not self.s or mode not in ("propose", "auto"):
                return "no session"
            self.s["mode"] = mode
            self.h["event"]("tune", f"Auto-tune switched to {mode} mode", dict(state="mode", mode=mode))
            if mode == "auto" and self.s.get("card") and self.s.get("pending") is not None:
                self.h["withdraw"](self.s["card"], "switched to auto")
                self.s["card"] = None
                self._go_to(self.s["pending"], "switched to auto", revert=True)
            self.changed = True
            return None

    # ------------------------------------------------------------ profiles
    def save(self, rider, force=False):
        with self.lock:
            s = self.s
            if not s:
                return "no session to save"
            rider = rider or s["rider"]
            if not rider:
                return "pick a rider first"
            st = s["search"].status
            value = s["search"].result
            if st == "capped" and not force:
                return ("pinned at the firmware cap: that is not a tuned value. Save anyway only if the rider "
                        "liked it (tick 'save anyway').")
            if value is None:
                if not force:
                    return f"not converged ({st}): tick 'save anyway' to save the value in force"
                value = self.value_now(s["g"]["name"])
            if value is None:
                return "no value to save"
            how = f"auto-tune {s['mode']}, {len(s['reps'])} reps, {st}" + (" (saved anyway)" if force else "")
            cur = self.profiles.save(rider, {s["g"]["name"]: value}, how, s["search"].why)
            self.h["event"]("profile", f"Saved {s['g']['name']} = {value:.3f} to {rider}'s profile ({how})",
                            dict(rider=rider, values=cur["values"], how=how))
            self.changed = True
            return None

    def revert_profile(self, rider):
        cur = self.profiles.revert(rider)
        if not cur:
            return f"{rider} has no earlier set to go back to"
        self.h["event"]("profile", f"{rider}'s profile reverted to the set of {cur['at']}: " +
                        ", ".join(f"{k} {v}" for k, v in cur["values"].items()), dict(rider=rider, values=cur["values"]))
        self.changed = True
        return None

    def reapply(self, rider):
        """Write the rider's profile values that the running build uses."""
        vals = self.profiles.current(rider)
        if not vals:
            return f"no profile for {rider}"
        d = bool(self.d_build())
        sets = [dict(name=k, value=v) for k, v in vals.items() if k in G.BY_NAME and G.BY_NAME[k]["d"] == d]
        if not sets:
            return f"{rider}'s profile has no values this build uses"

        def done(ok, summary):
            with self.lock:
                if ok:
                    for st in sets:
                        self.in_force[st["name"]] = st["value"]
                        self.in_force_src[st["name"]] = "written"
                    self.reboot = None
                self.changed = True
        err = self.h["apply"](sets, f"Re-apply {rider}'s profile", done)
        if err:
            return err
        self.h["event"]("profile", f"Re-applying {rider}'s profile: " +
                        ", ".join(f"{s['name']} {s['value']}" for s in sets), dict(rider=rider, sets=sets))
        return None

    def banner(self):
        rider = self.h["rider"]()
        if not rider or self.banner_dismissed:
            return None
        prof = self.profiles.current(rider)
        if not prof:
            return None
        d = bool(self.d_build())
        names = [k for k in prof if k in G.BY_NAME and G.BY_NAME[k]["d"] == d]
        diff = self.profiles.diff(rider, self.in_force, names)
        known = [x for x in diff if x[2] is not None]
        if self.reboot:
            return dict(kind="reboot", text=f"{self.reboot['why'].capitalize()}. Put {rider}'s values back?",
                        diff=[dict(name=n, profile=p, now=f) for n, p, f in diff])
        if known:
            return dict(kind="diff", text=f"The chair's values differ from {rider}'s profile.",
                        diff=[dict(name=n, profile=p, now=f) for n, p, f in diff])
        return None

    # ------------------------------------------------------------ noise floor
    def start_still(self, mode_now):
        with self.lock:
            if mode_now != "DISARM":
                return "Sit still in DISARM for this one (the chair must not move)."
            self.still = dict(until=time.time() + STILL_S, from_ms=self.last_chair_ms)
            self.h["event"]("tune", "Measuring how still the rider sits: 10 s in DISARM", dict(state="still"))
            self.changed = True
            return None

    def _finish_still(self):
        st, self.still = self.still, None
        T = self.tracks()
        xs, ys = [], []
        for t in T:
            for i in range(t.n):
                ms = t.t0 + R.L.STEP_MS * i
                if st["from_ms"] is not None and ms < st["from_ms"]:
                    continue
                if t.mode[i] == "DISARM" and t.x[i] is not None and t.y[i] is not None:
                    xs.append(t.x[i])
                    ys.append(t.y[i])
        if len(xs) < 40:
            self.h["event"]("tune", "Still measurement: not enough data (Bluetooth on? seated? DISARM?)", {})
            return
        sd = lambda v: (sum((a - sum(v) / len(v)) ** 2 for a in v) / len(v)) ** 0.5  # noqa: E731
        self.sway = round(max(sd(xs), sd(ys)), 3)
        self.h["event"]("tune", f"Sitting still, the CoP swayed {self.sway:.3f} in (x {sd(xs):.3f}, y {sd(ys):.3f}): "
                        "that sets the noise floor for this rider", dict(state="still-done", sway=self.sway))
        self.changed = True

    # ------------------------------------------------------------ the page
    def coach(self):
        s = self.s
        if self.still:
            return dict(big=f"Sit still: {max(0, self.still['until'] - time.time()):.0f} s", small="DISARM, hands where "
                        "you keep them, look ahead. Measuring the noise floor.")
        if not s:
            if not self.h["rider"]():
                return dict(big="Pick the rider (top bar), then a gain, then Start.", small="")
            return dict(big="Pick a gain and press Start tuning.", small="Turn first, then braking, then launch "
                        "(docs/AUTO-TUNE-ROUTINE.md). Re-read reach before the first set.")
        g = s["g"]
        n = len(s["reps"]) + 1
        exp = s["search"].expected()
        side = "right" if n % 2 else "left"
        if s["state"] == "applying":
            v = s["pending"]
            if s["mode"] == "auto":
                big = f"Roll easy: setting {g['label']} to {v:.3f}…" if v is not None else "Setting…"
            else:
                big = f"Tap 'Set over BT' on the card: {g['label']} → {v:.3f}" if v is not None else "Waiting for apply"
            return dict(big=big, small="Writes go in while in LEAN or DISARM (not REMOTE). Wait for 'read back'. "
                        + s.get("msg", ""))
        if s["state"] == "ready":
            if s.get("holding"):
                return dict(big=f"Holding… {s['holding']:.1f} s", small="Keep the lean exactly where it is.")
            move = MOVE_TEXT[g["move"]].format(side=side)
            return dict(big=f"Rep {n} of ~{exp}: {move}", small=f"{g['label']} is {self.value_now(g['name'])}. "
                        + s.get("msg", ""))
        if s["state"] == "finished":
            st, res = s["search"].status, s["search"].result
            big = {"converged": f"Done: {g['label']} tuned at {res:.3f}" if res is not None else "Done",
                   "capped": "Done: this rider needs more than the firmware allows",
                   "rolled_back": "Stopped: back to the last good value",
                   "max_reps": "Done without settling: read the chart",
                   "pinned_low": "Check the setup: at 0 and still too high"}.get(st, "Done")
            return dict(big=big, small=s["msg"] + " Save to rider keeps it; Stop + Revert puts back the old value.")
        return dict(big="Stopped", small=s.get("msg", ""))

    def status(self):
        with self.lock:
            s = self.s
            sess = None
            if s:
                sess = dict(rider=s["rider"], key=s["key"], label=s["g"]["label"], name=s["g"]["name"],
                            mode=s["mode"], state=s["state"], msg=s["msg"], reps=s["reps"][-30:],
                            search=s["search"].to_dict(), pending=s["pending"], revert_to=s["revert_to"],
                            card=s.get("card"), lo=s["g"]["lo"], hi=s["g"]["hi"], move=s["g"]["move"])
            return dict(session=sess, coach=self.coach(), in_force=self.in_force, in_force_src=self.in_force_src,
                        d_build=self.d_build(), set_line=self.set_line, banner=self.banner(), sway=self.sway,
                        gains=self.gain_list(), profiles=self.profiles.data["riders"], fit=self.fit,
                        still=bool(self.still))
