r"""Auto-tune from the command line: the same code the Pit Wall Tune panel runs.

    python -X utf8 tools\autotune score LOG --kind turn [--from 11:30 --to 11:50] [--value 0.235]
    python -X utf8 tools\autotune fit-turn LOG [--from .. --to ..]       # arx turn, rough
    python -X utf8 tools\autotune fit-still LOG [--current 0.2,0.2,0.235] # the REMOTE sit-still run
    python -X utf8 tools\autotune bowl [--truth 0.235]                    # the search on a synthetic bowl
    python -X utf8 tools\autotune script [--preset parker]                # the REMOTE script, phase by phase

LOG is a live CSV (logs\live\*.csv) or an SD log (logs\sd\*.BIN). --from/--to are on
the log's own clock (an SD log's clock is the chair's uptime). Reads logs only.
"""

import argparse
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.dirname(HERE))

from autotune import fits, gains, remote, reps, search  # noqa: E402

KIND_GAIN = {"turn": "turn", "brake": "brake", "launch": "launch", "spin": "d_yaw"}


def hhmmss(sec):
    if sec is None:
        return "--:--:--"
    tenths = int(round(sec * 10)) % 864000
    sec, f = divmod(tenths, 10)
    return f"{sec // 3600:02d}:{sec % 3600 // 60:02d}:{sec % 60:02d}.{f}"


def cmd_score(a):
    start = reps.L.parse_clock(a.start) if a.start else None
    end = reps.L.parse_clock(a.end) if a.end else None
    T = reps.tracks_from_file(a.log, start, end)
    g = gains.gain(a.gain or KIND_GAIN[a.kind])
    print(f"{os.path.basename(a.log)} {a.start or 'start'}..{a.end or 'end'}: {a.kind} reps scored for "
          f"{g['name']} at {a.value}")
    print(f"{'clock':>10} {'hold s':>6} {'m/s':>5} {'dir':>3} {'wobble':>7} {'body':>6} {'resid':>7} {'se':>5} "
          f"{'from':>5} run  why")
    rows = []
    for t in T:
        for r in reps.find(t, a.kind):
            s = reps.score(t, r, g, a.value)
            rows.append(s)
            f = lambda v, w=6, d=3: f"{v:{w}.{d}f}" if v is not None else " " * (w - 1) + "-"  # noqa: E731
            print(f"{hhmmss(s['clock']):>10} {s['hold_s']:6.1f} {f(s['speed'], 5, 2)} {s['direction'] or 0:+3d} "
                  f"{f(None if s['wobble'] is None else s['wobble'] * 100, 7, 1)} {f(s['body'])} "
                  f"{f(s['residual'], 7)} {f(s['se'], 5, 2)} {f(s.get('from_speed'), 5, 1)} "
                  f"{'YES' if s['runaway'] else ' - '}  {s['runaway_why']}")
    w = [s["wobble"] for s in rows if s["wobble"] is not None]
    b = [s["body"] for s in rows if s["body"] is not None]
    if rows:
        print(f"{len(rows)} reps; median wobble {reps.median(w) * 100 if w else float('nan'):.1f}; median body "
              f"{reps.median(b) if b else float('nan'):.3f} ({len(b)} with a reading); "
              f"{sum(1 for s in rows if s['runaway'])} runaway")
    else:
        print("no reps of that kind in the window")
    return 0


def cmd_fit_turn(a):
    start = reps.L.parse_clock(a.start) if a.start else None
    end = reps.L.parse_clock(a.end) if a.end else None
    r = fits.turn_from_ride(fits.tracks_for(a.log, start=start, end=end), rounds=a.rounds)
    print(r)
    return 0


def cmd_fit_still(a):
    cur = None
    if a.current:
        b, l, t = (float(v) for v in a.current.split(","))
        cur = {"brake": b, "launch": l, "turn": t}
    r = fits.still(fits.tracks_for(a.log), cur)
    print(r)
    return 0


def cmd_bowl(a):
    s, path = search.simulate_bowl(gains.gain(a.gain), a.truth, start=a.start_value, noise=a.noise, seed=a.seed)
    print(" -> ".join(f"{v:.3f}" for v in path))
    print(s.status, s.why)
    return 0


def cmd_script(a):
    sc = remote.Script.build(a.preset)
    for p in sc.phases:
        print(f"{p['t0']:6.1f} s  {p['dur']:5.1f} s  {p['say']}")
    print(f"total {sc.duration:.0f} s; limits {sc.limits}")
    return 0


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0], epilog=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = ap.add_subparsers(dest="cmd", required=True)
    p = sub.add_parser("score")
    p.add_argument("log")
    p.add_argument("--kind", choices=list(KIND_GAIN), required=True)
    p.add_argument("--gain", choices=[g["key"] for g in gains.GAINS])
    p.add_argument("--value", type=float, default=None, help="the gain in force during the window")
    p.add_argument("--from", dest="start")
    p.add_argument("--to", dest="end")
    p = sub.add_parser("fit-turn")
    p.add_argument("log")
    p.add_argument("--from", dest="start")
    p.add_argument("--to", dest="end")
    p.add_argument("--rounds", type=int, default=100)
    p = sub.add_parser("fit-still")
    p.add_argument("log")
    p.add_argument("--current")
    p = sub.add_parser("bowl")
    p.add_argument("--gain", default="turn")
    p.add_argument("--truth", type=float, default=0.235)
    p.add_argument("--start-value", type=float, default=0.0)
    p.add_argument("--noise", type=float, default=0.03)
    p.add_argument("--seed", type=int, default=1)
    p = sub.add_parser("script")
    p.add_argument("--preset", default="default", choices=list(remote.PRESETS))
    a = ap.parse_args(argv)
    return {"score": cmd_score, "fit-turn": cmd_fit_turn, "fit-still": cmd_fit_still, "bowl": cmd_bowl,
            "script": cmd_script}[a.cmd](a)


if __name__ == "__main__":
    sys.exit(main())
