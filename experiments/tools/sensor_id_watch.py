r"""Live sensor-identification watcher: press one corner at a time and it says
which channel responded, and whether that matches the firmware's layout.

    python -X utf8 experiments\tools\sensor_id_watch.py [--threshold 60]

Reads the tap's logs/live/current.csv (the 20 Hz F,B,L,R columns, empty-seat
zeroed by the firmware). A press is reported once it has held for 0.3 s with
one channel clearly the largest, and again each time the dominant channel
changes. Expected corners come from src/driveModes/lean_layout.h.
"""
import argparse, os, time

HERE = os.path.dirname(os.path.abspath(__file__))
CSV = os.path.join(HERE, "..", "..", "wheelchair-firmware", "logs", "live", "current.csv")
EXPECTED = {"F": "front-left", "B": "back-left", "L": "back-right", "R": "front-right"}
NAMES = ["F", "B", "L", "R"]


def rows(path):
    with open(path, encoding="utf-8", errors="replace") as f:
        f.seek(0, 2)
        while True:
            line = f.readline()
            if not line:
                time.sleep(0.05)
                continue
            p = line.strip().split(",")
            if len(p) < 7 or not p[1].lstrip("-").isdigit():
                continue
            try:
                yield p[0], [float(x) for x in p[2:6]]
            except ValueError:
                continue


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--threshold", type=float, default=60, help="counts above zero that count as a press")
    a = ap.parse_args()
    print("watching; press one corner at a time", flush=True)
    current, since, reported = None, 0.0, None
    for stamp, v in rows(CSV):
        top = max(range(4), key=lambda i: v[i])
        rest = sorted(v, reverse=True)[1]
        pressed = v[top] >= a.threshold and v[top] >= 2 * max(rest, 1)
        cand = NAMES[top] if pressed else None
        if cand != current:
            current, since = cand, time.monotonic()
            continue
        if time.monotonic() - since >= 0.3 and current != reported:
            if current:
                vals = " ".join(f"{n}={x:.0f}" for n, x in zip(NAMES, v))
                print(f"{stamp} PRESS -> {current} (firmware expects {EXPECTED[current]})  [{vals}]", flush=True)
            else:
                print(f"{stamp} released", flush=True)
            reported = current


if __name__ == "__main__":
    try:
        main()
    except KeyboardInterrupt:
        pass
