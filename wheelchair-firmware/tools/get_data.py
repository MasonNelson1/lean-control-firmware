r"""One-click "Get data": make sure the chair's Bluetooth log is being captured,
and say how much of the last few minutes actually arrived.

    python -X utf8 wheelchair-firmware\tools\get_data.py [minutes]
    .venv/bin/python tools/get_data.py [minutes]          (Linux, from wheelchair-firmware/)

Click it after a ride, before telling Claude to look. It:
  1. starts the Bluetooth tap (tools\chair_tap.py) in its own window if no tap is
     writing logs\live\current.csv;
  2. prints, minute by minute, what share of the 20 rows a second came through
     and how many of them were slow far-over turns (the 180s);
  3. ends on one line: DATA OK, DATA PATCHY (with the gaps), or NO DATA.

It only reads the log the tap has already written: what the radio dropped is
gone, and this says so instead of hiding it.
"""

import datetime as dt
import os
import subprocess
import sys
import time

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)
CURRENT = os.path.join(ROOT, "logs", "live", "current.csv")
ROWS_PER_MINUTE = 20 * 60


def say(text=""):
    print(text, flush=True)


def tap_alive(seconds=8):
    try:
        return time.time() - os.path.getmtime(CURRENT) < seconds
    except OSError:
        return False


def start_tap():
    cmd = [sys.executable, "-X", "utf8", os.path.join(HERE, "chair_tap.py")]
    if os.name == "nt":
        subprocess.Popen(cmd, cwd=ROOT, creationflags=subprocess.CREATE_NEW_CONSOLE)
        return
    # Linux: detached, so it outlives this script and the terminal; its console goes to logs/live/tap.out.
    os.makedirs(os.path.dirname(CURRENT), exist_ok=True)
    out = open(os.path.join(os.path.dirname(CURRENT), "tap.out"), "ab")
    subprocess.Popen(cmd, cwd=ROOT, stdin=subprocess.DEVNULL, stdout=out, stderr=subprocess.STDOUT,
                     start_new_session=True)


def tail_rows(minutes):
    """(host_time, fields) of the telemetry rows in the last `minutes`, read from the end of the log."""
    try:
        size = os.path.getsize(CURRENT)
    except OSError:
        return []
    want = min(size, int(minutes * 60 * 14000))  # about 12 kB a second at most
    with open(CURRENT, "rb") as f:
        f.seek(size - want)
        text = f.read().decode("utf-8", "replace")
    since = (dt.datetime.now() - dt.timedelta(minutes=minutes)).strftime("%H:%M:%S")
    rows = []
    for line in text.splitlines()[1:]:
        parts = line.split(",")
        if len(parts) < 19 or len(parts[0]) < 8 or parts[0][2] != ":" or parts[0] < since:
            continue
        if parts[1].startswith("DBG") or not parts[1].strip().isdigit():
            continue
        rows.append(parts)
    return rows


def number(text):
    try:
        return float(text)
    except ValueError:
        return float("nan")


def main():
    minutes = float(sys.argv[1]) if len(sys.argv) > 1 else 6.0
    if not tap_alive():
        say("The Bluetooth tap is not writing. Starting it " +
            ("in its own window..." if os.name == "nt" else "in the background (console: logs/live/tap.out)..."))
        start_tap()
        for _ in range(20):
            time.sleep(1)
            if tap_alive(3):
                break
        if not tap_alive(5):
            say("NO DATA: the tap started but nothing is arriving. Is the chair on, and is another program "
                "(the dashboard) holding the Bluetooth link?")
            return 2
        say("Tap is running. Data from before this moment was not captured.")

    rows = tail_rows(minutes)
    if not rows:
        say(f"NO DATA: no telemetry rows in the last {minutes:.0f} minutes.")
        return 2

    by_minute = {}
    for p in rows:
        m = p[0][:5]
        turn, left, right = number(p[9]), number(p[15]), number(p[16])
        pivot = abs(turn) > 0.8 and abs(left + right) / 2 < 30
        got, piv = by_minute.get(m, (0, 0))
        by_minute[m] = (got + 1, piv + (1 if pivot else 0))

    say(f"Last {minutes:.0f} minutes of chair data (20 rows a second expected):")
    say("  minute   arrived   slow far-over turn rows")
    now_minute = dt.datetime.now().strftime("%H:%M")
    worst = 100.0
    for m in sorted(by_minute):
        got, piv = by_minute[m]
        share = 100.0 * got / ROWS_PER_MINUTE
        note = " (this minute, still filling)" if m == now_minute else ""
        if m != now_minute and m != min(by_minute):
            worst = min(worst, share)
        say(f"  {m}    {share:5.0f}%   {piv:5d}{note}")

    times = [p[0] for p in rows]
    gaps = []
    for a, b in zip(times, times[1:]):
        try:
            ta = dt.datetime.strptime(a[:12], "%H:%M:%S.%f")
            tb = dt.datetime.strptime(b[:12], "%H:%M:%S.%f")
        except ValueError:
            continue
        d = (tb - ta).total_seconds()
        if d > 3:
            gaps.append((a[:8], d))
    total_pivot = sum(p for _, p in by_minute.values())
    if gaps:
        say("  gaps over 3 s: " + ", ".join(f"{t} ({d:.0f} s)" for t, d in gaps[-6:]))
    last_age = time.time() - os.path.getmtime(CURRENT)
    say(f"  last line {last_age:.0f} s ago; {total_pivot} rows of slow far-over turns in the window")

    if worst >= 70 and not gaps:
        say("DATA OK: tell Claude to look.")
        return 0
    say("DATA PATCHY: some of the ride did not arrive (see above). Claude can only read what is listed.")
    return 1


if __name__ == "__main__":
    sys.exit(main())
