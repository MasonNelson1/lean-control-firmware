r"""Follow the tap log and print one line per meaningful chair event, aggregated
and rate-limited, for a background monitor (every printed line interrupts
whoever is watching, so it stays quiet unless something happened).

    python -X utf8 tools\chair_watch.py                 # follow logs/live/current.csv forever
    python -X utf8 tools\chair_watch.py --quiet-bench   # hold button summaries until a bench run ends
    python -X utf8 tools\chair_watch.py --replay --file logs/live/X.csv [--since 19:28 --until 19:30]

Immediate, one line each: VESC fault, regen trip/reset/refusal, every change of
the regen limit in force (and once a minute while it is below its baseline), link down/up
(flapping collapsed into one line), boot (with the firmware stamp, NEW when
it changed), mode changes (a burst within 1 s is one line, with the safety
brake and sensor-fault disarms that came with it), VESC write done/failed/
refused, bench start/refused/end (the end line carries bench_report's verdict).

Aggregated: button glitches at most one line per 10 s per button line, with
count, bench step, wheel speed and motor current; data health (clipped lines
> 2%, stale VESC status, Teensy drops, CAN TX failures, bus voltage outside
48-57 V, hot FETs, stalls, a slowed main loop) at most once a minute.

Every line starts with HH:MM:SS, never echoes a raw log line, and stays under
160 characters. Survives the tap restarting (current.csv truncated and
rewritten) and the file not existing yet.
"""

import argparse
import datetime as dt
import os
import sys
import time

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import chair_lines as cl  # noqa: E402

GLITCH_WINDOW = 10.0      # s: one glitch line per button line at most this often
GLITCH_CHRONIC = 60.0     # s: ... and this often while a line keeps glitching window after window
FAULT_REPEAT = 10.0       # s: the same VESC fault again within this is counted, not printed
HEALTH_WINDOW = 60.0      # s: one health line at most this often
BURST = 1.0               # s: mode/brake/disarm events this close together are one line
BOOT_WAIT = 8.0           # s: hold the boot line for the firmware stamp (DBG BOOT at up=5)
LINK_UP_WAIT = 5.0        # s: hold "link up" to merge it with a boot that follows
POWER_WAIT = 3.0          # s: hold a battery on/off line to merge it with a restart found just after
FLAP_QUIET = 30.0         # s: a link change this soon after a printed one is flapping
SILENT = 10.0             # s: no line and no tap message for this long: say so
CLIP_ALERT = 0.06         # this link clips 2-4% of lines all the time; say so only when it is worse
MAX_LEN = 159


def fmt_range(a, b):
    return cl.clock(a) if b - a < 1 else f"{cl.clock(a)}–{cl.clock(b)}"


class Watch:
    def __init__(self, out=print, quiet_bench=False):
        self.out = out
        self.quiet_bench = quiet_bench
        self.tr = cl.Tracker()
        self.now = None
        self.last_line = None
        self.silent = False
        self.glitch = {}          # line -> bucket
        self.held = {}            # line -> bucket held for the bench end (--quiet-bench)
        self.burst = None
        self.boot = None
        self.link_up_pending = None
        self.link_printed = -1e9
        self.flap = None
        self.down_at = None
        self.health = None
        self.health_closing = None  # a finished minute, printed 5 s later
        self.fault_rep = {}         # (side, fault) -> repeats after the printed one
        self.glitch_last = {}       # button line -> when its last glitch line closed
        self.power_pending = None   # a battery change, held POWER_WAIT s to merge with a restart
        self.regen_said = -1e9      # when a regen-limit line was last printed (its DBG BATT echo is skipped)

    # ------------------------------------------------------------------ output
    def say(self, t, msg):
        """Print one line: HH:MM:SS (t) then msg; t=None when msg starts with its own time range."""
        line = msg if t is None else f"{cl.clock(t)} {msg}"
        if len(line) > MAX_LEN:
            line = line[:MAX_LEN - 1] + "…"
        self.out(line)

    # ------------------------------------------------------------------ input
    def feed(self, t, text):
        self.tick(t)
        if self.silent:
            self.say(t, f"log resumed after {t - self.last_line:.0f} s of silence")
            self.silent = False
        self.last_line = t
        for e in self.tr.feed(t, text):
            self.on(e)
        self.tick(t)

    def on(self, e):
        k = e.kind
        if k == "glitch":
            self._glitch(e)
        elif k in ("mode", "brake", "sensor-disarm", "regen-set", "flip"):
            self._burst(e)
        elif k == "flip-clear":
            self.say(e.t, f"flip latch cleared by LEAN (tilt L {e.data.get('tL')}° R {e.data.get('tR')}°)")
        elif k == "flip-blocked":
            d = e.data
            self.say(e.t, f"flip latched: {d.get('btn')} press ignored ({d.get('why')}, tilt L {d.get('tL')}° "
                          f"R {d.get('tR')}°)")
        elif k == "imu-disagree":
            self.say(e.t, f"IMUs DISAGREE on tilt: L {e.data.get('tL')}° R {e.data.get('tR')}°")
        elif k == "imu-level":
            if e.key == "request":
                self.say(e.t, "IMU level capture requested")
            else:
                self.say(e.t, f"IMU {e.key} levelled ({e.data.get('why', '?')}; was {e.data.get('before')}°)")
        elif k == "imu-state" and (e.data["to"] in ("x", "z") or (e.data["to"] == "s" and e.data["frm"] == "o")):
            self.say(e.t, f"IMU {e.key} out of the flip check: "
                          + {"x": "AHRS disagrees with its accelerometer",
                             "z": "it reads all zeros (switched off in that VESC's app config)"}.get(
                              e.data["to"], "no replies"))
        elif k == "fault":
            d = e.data
            where = (f"on {d['vin']:.1f} V standby (battery off)" if d.get("standby") else "at power-up")
            if d.get("boot") and self.boot:
                self.boot["notes"].append(f"VESC {e.key} {d['name']} fault on {d['vin']:.1f} V standby"
                                          if d.get("standby") else f"VESC {e.key} {d['name']} fault {where}")
            elif d.get("boot"):
                self.say(e.t, f"VESC {e.key} fault {d['name']} {where}"
                              + ("" if d.get("src") == "VFAULT" else " (seen in VVAL)"))
            else:
                key = (e.key, d["name"])
                rp = self.fault_rep.get(key)
                if rp is not None and e.t - rp["t0"] < FAULT_REPEAT:
                    rp["n"] += 1
                    rp["t1"] = e.t
                    return
                if rp is not None:
                    self._print_fault_rep(key)
                self.fault_rep[key] = {"t0": e.t, "t1": e.t, "n": 0}
                self.say(e.t, f"VESC {e.key} FAULT {d['name']} (code {d['code']})"
                              f" I {self._n(d.get('imot'))} A, ERPM {self._n(d.get('erpm'), '.0f')}, "
                              f"vin {self._n(d.get('vin'))} V"
                              + ("" if d.get("src") == "VFAULT" else " (from VVAL; VFAULT line lost)"))
        elif k == "power":
            on = e.data["on"]
            for h in (self.health, self.health_closing):
                if not on and h:                    # the ramp-down before "off" is not news
                    h["ev"] = {kind: [x for x in xs if not (cl.power_noise(x) and e.t - x.t <= 5.0)]
                               for kind, xs in h["ev"].items()}
            self.power_pending = e if e.data["changed"] and not self.boot else None   # a pending boot line says it
            if self.boot and self.boot["stamp"]:
                self._print_boot()
        elif k == "would-disarm":
            key = ("would-disarm", e.key)
            rp = self.fault_rep.get(key)
            if rp is not None and e.t - rp["t0"] < FAULT_REPEAT:
                rp["n"] += 1
                rp["t1"] = e.t
                return
            if rp is not None:
                self._print_fault_rep(key)
            self.fault_rep[key] = {"t0": e.t, "t1": e.t, "n": 0, "label": f"WOULD-DISARM {e.key} (no disarm)"}
            self.say(e.t, f"WOULD-DISARM {e.key}, log-only build: NO disarm {e.data['detail']}".rstrip())
        elif k == "cop-jump-live":
            self.say(e.t, f"CoP jump, all channels live (no disarm) raw={e.data.get('raw')}")
        elif k == "vesc-silent":
            self.say(e.t, f"VESC {e.key} NOT REPORTING on CAN (STATUS_1 "
                          + ("never seen" if e.data["age"] < 0 else f"{e.data['age']:.0f} ms old") + ")")
        elif k == "vesc-back":
            self.say(e.t, f"VESC {e.key} reporting again after {e.data['secs']:.0f} s")
        elif k == "regen-limit":
            # The limit in force changed (DBG EVT regen-limit): at once, loud when it is under the baseline.
            d = e.data
            lim, base = cl.fnum(d.get("lim")), cl.fnum(d.get("base"))
            below = lim is not None and base is not None and lim < base - 0.05
            rest = f", pack {d['vrest']} V at rest" if d.get("why") == "voltage" and d.get("vrest") else ""
            self.regen_said = e.t
            self.say(e.t, f"{'REGEN LIMIT' if below else 'regen limit'} {d.get('lim')} A"
                          f"{' BELOW the ' + str(d.get('base')) + ' A baseline' if below else ''} "
                          f"(was {d.get('was')}) why={d.get('why')}{rest}")
        elif k == "regen-state":
            # The same from the 1 Hz DBG BATT line, in case the event line was lost, and a reminder
            # every minute while the limit stays under the baseline.
            d = e.data
            why = d.get("why", "?")
            if d["below"] and d["still"]:
                self.say(e.t, f"REGEN LIMIT still {d['lim']:.1f} A, below the {d['base']:.1f} A baseline for "
                              f"{d['secs'] / 60:.0f} min (why={why})")
            elif d["below"] and e.t - self.regen_said > 3:
                self.say(e.t, f"REGEN LIMIT {d['lim']:.1f} A is BELOW the {d['base']:.1f} A baseline (why={why}: "
                              f"{cl.REGEN_WHY.get(why, '?')})")
            elif not d["below"] and e.t - self.regen_said > 3:
                self.say(e.t, f"regen limit back at {d['lim']:.1f} A (baseline {d['base']:.1f}) after "
                              f"{d['secs']:.0f} s below")
        elif k == "regen-unconfirmed":
            d = e.data
            self.say(e.t, f"regen limit NOT CONFIRMED on the VESCs: want {d['lim']:.1f} A, read-back L/R "
                          f"{self._n(d.get('rbL'))}/{self._n(d.get('rbR'))} (waiting for: {d.get('wait')})")
        elif k == "regen-correct":
            d = e.data
            self.say(e.t, f"VESC id={d.get('id')} was found holding {d.get('found')} A of regen; set to {d.get('to')} A")
        elif k == "regen-setting":
            self.say(e.t, f"regen setting changed to {e.data.get('setting')} A (was {e.data.get('was')})")
        elif k in ("regen-trip", "regen-reset", "regen-refused", "regen-mismatch", "regen-giveup"):
            d = e.data
            det = " ".join(f"{a}={d[a]}" for a in ("why", "vin", "iin", "limit", "set", "id", "readback", "failures")
                           if a in d)
            self.say(e.t, f"{k.upper() if k == 'regen-trip' else k} {det}")
        elif k == "link-down":
            for h in (self.health, self.health_closing):
                if h:                               # an e-stop: the bus ramp-down before the link died
                    h["ev"] = {kind: [x for x in xs if not (cl.power_noise(x) and e.t - 5.0 - x.t <= 5.0)]
                               for kind, xs in h["ev"].items()}
            self._link_down(e)
        elif k == "link-up":
            self._link_up(e)
        elif k == "boot":
            if self.boot:
                self._print_boot()
            notes = []
            if self.link_up_pending is not None:
                notes.append(self._link_up_text(self.link_up_pending))
                self.link_up_pending = None
            self.power_pending = None
            restart = e.data.get("why", "").startswith("uptime")
            self.boot = {"t": e.data.get("at") or e.t if restart else e.t, "deadline": self.now + BOOT_WAIT,
                         "mode": e.data.get("mode"), "stamp": None, "notes": [], "pre": notes,
                         "restart_at": e.t if restart else None, "link": "link was down" in e.data.get("why", "")}
        elif k == "stamp":
            if self.boot:
                self.boot["stamp"] = e.data
                if self.tr.power is not None:       # else wait (to BOOT_WAIT) to say if the battery is on
                    self._print_boot()
            elif e.data.get("was") and e.data["was"] != e.data["stamp"]:
                self.say(e.t, f"firmware stamp changed {e.data['was']} → {e.data['stamp']} without a boot line")
        elif k == "vwrite":
            d = e.data
            ch = "; ".join(d["changes"]) or "?"
            if d["ok"]:
                self.say(e.t, f"VESC write {e.key} {d['cfg']} done: {ch}")
            else:
                self.say(e.t, f"VESC write {e.key} {d['cfg']} FAILED result={d['result']} {d['why']}: {ch}")
        elif k == "vwrite-refused":
            self.say(e.t, f"VESC write {e.key} {e.data['cfg']} refused why={e.data['why']}")
        elif k == "bench-begin":
            self.say(e.t, f"bench run started ({e.data.get('steps') or '?'} steps)")
        elif k == "bench-refused":
            self.say(e.t, f"bench refused why={e.data['why']}")
        elif k == "bench-end":
            self.say(e.t, f"bench ended ({fmt_range(e.data['begin'], e.t)}): {cl.headline(self.tr.bench_last)}")
            for line in list(self.held):
                self._print_glitch(line, self.held.pop(line))
        elif k in ("gap", "stale-vesc", "can-txfail", "can-err", "bt-drop", "vbus", "hot", "loop-slow", "ctrl-stall"):
            self._health(e)

    def _print_fault_rep(self, key):
        rp = self.fault_rep.pop(key)
        if rp["n"]:
            label = rp.get("label") or f"VESC {key[0]} {key[1]}"
            self.say(None, f"{fmt_range(rp['t0'], rp['t1'])} {label} again ×{rp['n']}")

    def _print_power(self, e):
        d = e.data
        if d["on"]:
            self.say(e.t, f"main battery ON ({d['v']:.1f} V)")
        else:
            self.say(e.t, f"main battery OFF (bus {d['v']:.1f} V: VESCs on standby; driving impossible)")

    @staticmethod
    def _n(v, spec=".1f"):
        return "?" if v is None else format(v, spec)

    # ------------------------------------------------------------------ glitches
    def _glitch(self, e):
        hold = self.quiet_bench and (self.tr.bench is not None or e.data.get("step"))
        store = self.held if hold else self.glitch
        b = store.get(e.key)
        if b is None:
            last = self.glitch_last.get(e.key)
            chronic = last is not None and e.t - last < 5.0     # still glitching: widen the window
            b = store[e.key] = {"t0": e.t, "t1": e.t, "n": 0, "steps": {}, "rpm": [], "cur": [], "us": [], "how": {},
                                "window": GLITCH_CHRONIC if chronic else GLITCH_WINDOW, "chronic": chronic}
        b["t1"] = e.t
        b["n"] += 1
        st = e.data.get("step")
        if st:
            b["steps"][st] = b["steps"].get(st, 0) + 1
        for key in ("rpm", "cur", "us"):
            if e.data.get(key) is not None:
                b[key].append(e.data[key])
        how = e.data.get("how") or "?"
        b["how"][how] = b["how"].get(how, 0) + 1

    def _print_glitch(self, line, b):
        ctx = []
        if b["steps"]:
            steps = sorted(b["steps"].items(), key=lambda kv: -kv[1])
            s = "bench " + ", ".join(f"{k}" if len(steps) == 1 else f"{k} ×{v}" for k, v in steps[:4])
            if len(steps) > 4:
                s += ", …"
            ctx.append(s)
        r = sorted(b["rpm"])
        if r:
            lo, hi, med = r[0], r[-1], r[len(r) // 2]
            ctx.append(f"{med:.0f} RPM" if hi - lo < 3 else f"{lo:.0f}–{hi:.0f} RPM (median {med:.0f})")
        if b["cur"]:
            ctx.append(f"|I|≤{max(b['cur']):.1f} A")
        if b["us"]:
            ctx.append(f"longest {max(b['us']):.0f} µs" if max(b["us"]) >= 1 else "all < 1 µs")
        if b.get("chronic"):
            ctx.insert(0, "still going")
        self.say(None, f"{fmt_range(b['t0'], b['t1'])} {line.upper()} glitches ×{b['n']}"
                          + (f" ({', '.join(ctx)})" if ctx else ""))

    # ------------------------------------------------------------------ bursts
    def _burst(self, e):
        if self.burst is None:
            self.burst = {"t0": e.t, "items": []}
        self.burst["items"].append(e)

    def _print_burst(self):
        items, parts, chain = self.burst["items"], [], None
        for e in items:
            d = e.data
            if e.kind == "mode":
                step = f"{d['to']} ({d['why']})" if d.get("why") not in (None, "?") else d["to"]
                if chain is None:
                    chain = [d["frm"] or "?", step]
                    parts.append(chain)
                else:
                    chain.append(step)
            elif e.kind == "brake":
                parts.append(f"safety brake {'ON' if d['on'] else 'off'} ({d['why']})")
            elif e.kind == "sensor-disarm":
                parts.append(f"SENSOR FAULT {e.key} raw={d.get('raw')}")
            elif e.kind == "flip":
                parts.append(f"FLIP STOP tilt {self._n(d['tilt'], '.0f')}° rate {self._n(d['rate'], '.0f')}°/s "
                             f"src {e.key} trig {d['trig']}")
            elif e.kind == "regen-set":
                parts.append(f"regen limit {d.get('set')} A id={d.get('id')} read-back {d.get('readback')}")
        text = "; ".join("mode " + "→".join(p) if isinstance(p, list) else p for p in parts)
        self.say(self.burst["t0"], text)
        self.burst = None

    # ------------------------------------------------------------------ boot / link
    def _print_boot(self):
        b = self.boot
        self.boot = None
        s = b["stamp"]
        if s:
            fw = f"firmware {s['stamp']}"
            if s.get("was") and s["was"] != s["stamp"]:
                fw += f" NEW (was {s['was']})"
            elif s.get("new"):
                fw += " (first boot of this build)"
        else:
            fw = "firmware stamp not seen yet"
        what = ("chair booted" if b["restart_at"] is None else
                f"chair restarted at ~{cl.clock(b['restart_at'])} " +
                ("while the link was down" if b["link"] else "(its boot lines were lost)"))
        pw = "" if self.tr.power is None else ", battery on" if self.tr.power else ", battery OFF"
        parts = b["pre"] + [f"{what}: {fw}, {self.tr.mode or b['mode'] or '?'}{pw}"] + b["notes"]
        self.say(b["t"], "; ".join(parts))

    def _link_up_text(self, t_up):
        down = f" after {t_up - self.down_at:.0f} s" if self.down_at is not None else ""
        return f"link up{down}"

    def _link_down(self, e):
        self.down_at = e.t
        if self.link_up_pending is not None:      # an up we were holding, then down again: flapping
            self.link_up_pending = None
            self.flap = self.flap or {"t0": e.t, "downs": 0}
        if self.flap is not None or e.t - self.link_printed < FLAP_QUIET:
            self.flap = self.flap or {"t0": e.t, "downs": 0}
            self.flap["downs"] += 1
            self.flap["last"] = e.t
            return
        self.say(e.t, f"link DOWN ({e.data.get('why') or 'no data'})")
        self.link_printed = e.t

    def _link_up(self, e):
        if self.flap is not None:
            self.flap["last"] = e.t
            self.flap["up"] = e.t
            return
        if self.down_at is None:
            self.say(e.t, "link up")
            self.link_printed = e.t
            return
        self.link_up_pending = e.t

    # ------------------------------------------------------------------ health
    def _health(self, e):
        if e.data.get("boot"):
            return                                 # power-up noise (VESCs not reporting yet, 4.8 V)
        if e.kind == "can-txfail" and ((e.data.get("up") or 999) < 90 or self.tr.power is False):
            return                                 # every boot adds ~1640 while the VESCs come up
        h = self._health_bucket(e.t)
        h["ev"].setdefault(e.kind, []).append(e)

    def _health_bucket(self, t):
        if self.health is None:
            st = self.tr.stats
            self.health = {"t0": t, "ev": {}, "lines0": st["lines"], "clip0": st["clipped"]}
        return self.health

    def _close_health(self, t):
        h, st = self.health, self.tr.stats
        self.health = None
        h.update(t1=t, lines=st["lines"] - h["lines0"], clipped=st["clipped"] - h["clip0"], print_at=t + 5.0)
        return h

    def _print_health(self, h):
        t, lines, clipped = h["t1"], h["lines"], h["clipped"]
        if self.tr.power is False:   # the VESCs are off: CAN errors and silence are expected
            for kind in ("can-err", "can-txfail", "stale-vesc"):
                h["ev"].pop(kind, None)
        parts = []
        if lines and clipped / lines > CLIP_ALERT and clipped >= 10:
            parts.append(f"clipped {100 * clipped / lines:.1f}% ({clipped} lines)")
        ev = h["ev"]
        for side in ("L", "R"):
            es = [x for x in ev.get("stale-vesc", []) if x.key == side]
            if es:
                ages = [x.data["age"] for x in es]
                parts.append(f"VESC {side} stale ×{len(es)} ("
                             + ("never heard" if min(ages) < 0 else f"max {max(ages):.0f} ms") + ")")
        if ev.get("can-txfail"):
            parts.append(f"CAN TX fail +{sum(x.data['n'] for x in ev['can-txfail']):.0f}")
        if ev.get("can-err"):
            parts.append(f"CAN {ev['can-err'][-1].key}={ev['can-err'][-1].data['n']:.0f}")
        if ev.get("bt-drop"):
            parts.append(f"Teensy dropped {sum(x.data['n'] for x in ev['bt-drop']):.0f} lines")
        if ev.get("vbus"):
            vs = [x.data["v"] for x in ev["vbus"]]
            parts.append(f"bus {min(vs):.1f}–{max(vs):.1f} V")
        if ev.get("hot"):
            parts.append("FET " + ", ".join(f"{x.key} {x.data['fetC']:.0f} °C" for x in ev["hot"][-2:]))
        if ev.get("gap"):
            parts.append(f"data stalled ×{len(ev['gap'])} (longest {max(x.data['secs'] for x in ev['gap']):.1f} s)")
        if ev.get("ctrl-stall"):
            parts.append(f"control loop stalled ×{len(ev['ctrl-stall'])} (longest tick gap "
                         f"{max(x.data['ms'] for x in ev['ctrl-stall']):.0f} ms)")
        for x in ev.get("loop-slow", []):
            parts.append(f"main loop slowed {x.data['ref'] / 1000:.0f}k→{x.data['loops'] / 1000:.1f}k/s")
        if parts:
            self.say(None, f"{fmt_range(h['t0'], t)} health: " + "; ".join(parts))

    # ------------------------------------------------------------------ time
    def tick(self, now):
        """Flush what is due at time `now` (a line's time, or the wall clock while idle)."""
        if now is None:
            return
        self.now = now if self.now is None else max(self.now, now)
        now = self.now
        if self.last_line is not None and not self.silent and now - self.last_line > SILENT \
                and self.tr.link_up is not False:
            self.say(self.last_line, "log silent: no lines from the tap (tap stopped? laptop asleep?)")
            self.silent = True
        if self.burst and now - self.burst["t0"] >= BURST:
            self._print_burst()
        if self.boot and now >= self.boot["deadline"]:
            self._print_boot()
        if self.power_pending is not None and now - self.power_pending.t >= POWER_WAIT:
            self._print_power(self.power_pending)
            self.power_pending = None
        if self.link_up_pending is not None and now - self.link_up_pending >= LINK_UP_WAIT:
            self.say(self.link_up_pending, self._link_up_text(self.link_up_pending))
            self.link_printed = self.link_up_pending
            self.link_up_pending = None
            self.down_at = None
        if self.flap is not None and now - self.flap["last"] >= FLAP_QUIET:
            f = self.flap
            self.flap = None
            state = f"up since {cl.clock(f['up'])}" if f.get("up", -1) >= f["last"] else \
                f"STILL DOWN since {cl.clock(f['last'])}"
            self.say(None, f"{fmt_range(f['t0'], f['last'])} link flapping: {f['downs']} more drop(s); {state}")
            self.link_printed = now
            self.down_at = None if f.get("up", -1) >= f["last"] else f["last"]
        for line in list(self.glitch):
            b = self.glitch[line]
            if now - b["t0"] >= b.get("window", GLITCH_WINDOW):
                self._print_glitch(line, self.glitch.pop(line))
                self.glitch_last[line] = now
            elif b.get("chronic") and now - b["t1"] >= GLITCH_WINDOW:
                self._print_glitch(line, self.glitch.pop(line))   # it stopped: report now, not at 60 s
        for key in [k for k, rp in self.fault_rep.items() if now - rp["t0"] >= FAULT_REPEAT]:
            self._print_fault_rep(key)
        if self.health is None and self.last_line is not None:
            self._health_bucket(now)
        if self.health_closing and now >= self.health_closing["print_at"]:
            self._print_health(self.health_closing)
            self.health_closing = None
        if self.health and now - self.health["t0"] >= HEALTH_WINDOW:
            if self.health_closing:
                self._print_health(self.health_closing)
            self.health_closing = self._close_health(now)

    def flush(self):
        """End of a replay: print everything still held."""
        if self.power_pending is not None:
            self._print_power(self.power_pending)
            self.power_pending = None
        if self.burst:
            self._print_burst()
        if self.boot:
            self._print_boot()
        if self.link_up_pending is not None:
            self.say(self.link_up_pending, self._link_up_text(self.link_up_pending))
            self.link_up_pending = None
        for key in list(self.fault_rep):
            self._print_fault_rep(key)
        for store in (self.glitch, self.held):
            for line in list(store):
                self._print_glitch(line, store.pop(line))
        if self.health_closing:
            self._print_health(self.health_closing)
        if self.health:
            self._print_health(self._close_health(self.now or self.health["t0"]))


# ---------------------------------------------------------------------- driving it

def wall_secs():
    n = dt.datetime.now()
    return n.hour * 3600 + n.minute * 60 + n.second + n.microsecond / 1e6


class DayAxis:
    """Seconds of the day -> one increasing axis across midnight."""

    def __init__(self):
        self.day, self.prev = 0, None

    def __call__(self, t):
        if t is None:
            return None
        if self.prev is not None and t + self.day < self.prev - 43200:
            self.day += 86400
        v = t + self.day
        self.prev = max(self.prev or v, v)
        return v


def follow(path, w, poll=0.2, from_start=False):
    axis = DayAxis()
    f, pos, buf, first = None, 0, b"", True
    while True:
        try:
            size = os.stat(path).st_size
        except FileNotFoundError:
            w.tick(axis(wall_secs()))
            time.sleep(poll)
            continue
        if f is None or size < pos:
            if f:
                f.close()                      # the tap restarted and rewrote the file
            try:
                f = open(path, "rb")
            except OSError:
                time.sleep(poll)
                continue
            if first and not from_start:
                pos = f.seek(0, 2)
                buf = b""
            else:
                pos, buf = 0, b""
            first = False
        chunk = f.read()
        if not chunk:
            w.tick(axis(wall_secs()))
            time.sleep(poll)
            continue
        pos += len(chunk)
        buf += chunk
        *lines, buf = buf.split(b"\n")
        for raw in lines:
            text = raw.decode("utf-8", "replace").rstrip("\r")
            t = cl.line_secs(text)
            if t is None or len(text) < 13:
                continue
            w.feed(axis(t), text[13:])


def replay(path, w, since=None, until=None):
    with open(path, "rb") as f:
        f.readline()
        norm = cl.Clock(cl.first_time(f))
    start = norm.parse(since) if since else norm.first
    end = norm.parse(until) if until else None
    span = cl.read_span(path, start=start, end=end, context=0)
    for t, _, text in span["lines"]:
        w.feed(t, text)
    w.flush()


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0], epilog=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--file", default=os.environ.get("CHAIR_TAP", cl.LIVE))
    ap.add_argument("--quiet-bench", action="store_true", help="hold button summaries until a bench run ends")
    ap.add_argument("--replay", action="store_true", help="run through the file (or --since/--until) and exit")
    ap.add_argument("--from-start", action="store_true", help="follow, but start at the top of the file")
    ap.add_argument("--since")
    ap.add_argument("--until")
    a = ap.parse_args(argv)
    w = Watch(out=lambda s: print(s, flush=True), quiet_bench=a.quiet_bench)
    if a.replay:
        replay(a.file, w, a.since, a.until)
        return 0
    print(f"{cl.clock(wall_secs())} watching {os.path.normpath(a.file)}"
          f"{' (bench button summaries held to the end)' if a.quiet_bench else ''}", flush=True)
    try:
        follow(a.file, w, from_start=a.from_start)
    except KeyboardInterrupt:
        w.flush()
    except (BrokenPipeError, OSError) as e:    # whoever reads us went away
        if not isinstance(e, BrokenPipeError) and e.errno not in (22, 32):
            raise
    return 0


if __name__ == "__main__":
    sys.exit(main())
