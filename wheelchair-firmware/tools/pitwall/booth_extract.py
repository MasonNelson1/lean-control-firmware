r"""Cut a recorded ride for the booth screen's fallback loop (booth-media/replay.json).

    python -X utf8 tools\pitwall\booth_extract.py [LOG.csv] [--from 18:39:00] [--to 18:44:00] [--label TEXT]

Keeps LEAN rows only, with the full column count. Rows: [t_ms, F, B, L, R, speed, turn, leftActualRPM,
rightActualRPM]. The booth page always labels this as recorded.
"""
import argparse
import json
import os

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(os.path.dirname(HERE))
KEYS = ["time_ms", "F", "B", "L", "R", "speed", "turn", "leftActualRPM", "rightActualRPM"]


def hms(t):
    h, m, s = t.split(":")
    return int(h) * 3600 + int(m) * 60 + float(s)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("log", nargs="?", default=os.path.join(ROOT, "logs", "live", "2026-12-09-181110.csv"))
    ap.add_argument("--from", dest="lo", default="18:39:00")
    ap.add_argument("--to", dest="hi", default="18:44:00")
    ap.add_argument("--label", default="Recorded · Mason, practice")
    ap.add_argument("--out", default=os.path.join(HERE, "booth-media", "replay.json"))
    a = ap.parse_args()
    lo, hi = hms(a.lo), hms(a.hi)
    rows = []
    with open(a.log, encoding="utf-8", errors="replace") as f:
        header = f.readline().strip().split(",")
        idx = [header.index(k) for k in KEYS]
        for line in f:
            parts = line.rstrip("\n").split(",")
            if len(parts) != len(header) or parts[-1].strip() != "LEAN" or not parts[1].isdigit():
                continue
            try:
                t = hms(parts[0])
            except ValueError:
                continue
            if t < lo:
                continue
            if t > hi:
                break
            try:
                v = [float(parts[i]) for i in idx]
            except ValueError:
                continue
            v[0] = int(v[0])
            rows.append([v[0]] + [round(x, 3) for x in v[1:]])
    os.makedirs(os.path.dirname(a.out), exist_ok=True)
    with open(a.out, "w", encoding="utf-8") as f:
        json.dump(dict(label=a.label, keys=KEYS, rows=rows), f, separators=(",", ":"))
    print(f"{len(rows)} rows, {(rows[-1][0] - rows[0][0]) / 1000:.0f} s of chair time -> {a.out}")


if __name__ == "__main__":
    main()
