"""Poster diagram: how the battery was sized (CDR sections 7.1 and 12.3).

Writes battery-diagram.svg next to this file. Render to PNG with Edge:
  msedge --headless --screenshot=battery-diagram.png --window-size=1280,800
         --force-device-scale-factor=3 file:///.../battery-diagram.svg
Every number here is from the CDR (2026-11-30 working copy). Power uses wheel
torque and wheel speed (12.1 N·m × 16.2 rad/s); the CDR uses the motor side
(0.83 N·m × 236.2 rad/s). Same 522 W through the 14.55:1 reduction.

Equation colours: orange = measured by us, navy bold = calculated,
grey = assumed or known.
"""
import math
import random
from pathlib import Path

NAVY = "#2E3192"
INK = "#222222"
BODY = "#3A3A3A"
BAND = "#EEF0F8"
MEAS = "#C25E00"       # measured by us
MEAS_LIGHT = "#E9A464"
KNOWN = "#6E6E6E"      # assumed or known
SANS = "Arial, Helvetica, sans-serif"
MATH = "'Cambria Math', Cambria, 'Times New Roman', serif"

W, H = 1280, 800
CW, CH, GAP, M = 380, 270, 50, 20
TOP = 90
ROWS = (TOP, TOP + CH + 60)
COLS = (M, M + CW + GAP, M + 2 * (CW + GAP))


def sub(s):
    return f'<tspan baseline-shift="sub" font-size="68%">{s}</tspan>'


def sup(s):
    return f'<tspan baseline-shift="super" font-size="68%">{s}</tspan>'


def it(s):
    return f'<tspan font-style="italic">{s}</tspan>'


def var(name, subscript=None):
    return it(name) + (sub(subscript) if subscript else "")


def meas(s):
    return f'<tspan fill="{MEAS}" font-weight="bold">{s}</tspan>'


def calc(s):
    return f'<tspan fill="{NAVY}" font-weight="bold">{s}</tspan>'


def known(s):
    return f'<tspan fill="{KNOWN}">{s}</tspan>'


a = meas(var("a"))
Iw = calc(var("I", "w"))
tw = calc(var("τ", "w"))
P = calc(var("P"))
Iavg = calc(var("I", "avg"))

CARDS = [
    dict(title="Measure the players",
         body=["Phones on chairs in real games", "recorded acceleration. We cut",
               "crash spikes, averaged the rest."],
         eq=None,
         out="average acceleration, a", out_color=MEAS),
    dict(title="Measure the wheel",
         body=["We timed a Windex bottle of", "known weight falling on a rope",
               "wound around the wheel."],
         eq=(f"{Iw} = {meas(var('m', 'b'))}{known(var('r') + sup('2'))}"
             f"( {known(var('g'))}{meas(var('t') + sup('2'))} / 2{meas(var('h'))} − 1 )"),
         out="0.17 kg·m² per wheel"),
    dict(title="Model the chair",
         body=["Newton's laws for a 105 kg", "rider and chair give the",
               "torque each wheel needs."],
         eq=(f"{tw} = ({known(var('m') + var('r'))} / {known(var('N', 'd'))})({a} + {known(var('C', 'rr') + var('g'))})"
             f" + {Iw}{a} / {known(var('r'))}"),
         out="≈ 12 N·m per wheel"),
    dict(title="Find the power",
         body=["Torque × wheel speed, as if at", "full speed the whole time, with",
               "25% lost in the drivetrain."],
         eq=(f"{P} = 2{tw}{known(var('ω', 'w'))} / {known(var('η'))}"
             f" = 2({calc('12.1')})({known('16.2')}) / {known('0.75')}"),
         out="≈ 522 W"),
    dict(title="Find the current",
         body=["Divide power by the battery",
               "voltage, then round up for margin."],
         eq=f"{Iavg} = {P} / {known(var('V'))} = {calc('522 W')} / {known('48 V')} ≈ {calc('10.9 A')}",
         out="≈ 12 A average"),
    dict(title="Size the battery",
         body=["Two hours at 12 A, using only", "80% of the pack so it's never",
               "drained flat."],
         eq=(f"{calc(var('C'))} = {known(var('t'))}{Iavg} / {known('DoD')}"
             f" = ({known('2 h')})({calc('12 A')}) / {known('0.8')}"),
         out="30 Ah at 48 V"),
]


def sparkline(x0, y0, w, h):
    """Measured trace in orange, crash spikes greyed out, the average a in bold."""
    rnd = random.Random(7)
    n = 80
    base = y0 + h * 0.62
    pts, spikes = [], {20, 21, 54, 55}
    for i in range(n):
        x = x0 + (w - 40) * i / (n - 1)
        if i in spikes:
            y = y0 + 2 + rnd.random() * 4
        else:
            y = base + math.sin(i * 0.7) * h * 0.16 + (rnd.random() - 0.5) * h * 0.28
        pts.append((x, y))
    out = []
    # Draw the kept trace in runs that skip the crash segments.
    run = []
    for i, p in enumerate(pts):
        if i in spikes:
            if len(run) > 1:
                out.append(f'<polyline points="{" ".join(f"{x:.1f},{y:.1f}" for x, y in run)}" fill="none" '
                           f'stroke="{MEAS_LIGHT}" stroke-width="2" stroke-linejoin="round"/>')
            run = [p]
        else:
            run.append(p)
    out.append(f'<polyline points="{" ".join(f"{x:.1f},{y:.1f}" for x, y in run)}" fill="none" '
               f'stroke="{MEAS_LIGHT}" stroke-width="2" stroke-linejoin="round"/>')
    for i in sorted(spikes):
        if i - 1 not in spikes:
            seg = pts[i - 1:i + 3]
            p = " ".join(f"{x:.1f},{y:.1f}" for x, y in seg)
            out.append(f'<polyline points="{p}" fill="none" stroke="#B5B5B5" stroke-width="2" stroke-dasharray="4 3"/>')
            out.append(f'<text x="{seg[1][0] + 14:.1f}" y="{y0 + 12:.1f}" font-family="{SANS}" font-size="15" fill="{KNOWN}">crash</text>')
    out.append(f'<line x1="{x0}" y1="{base:.1f}" x2="{x0 + w - 40}" y2="{base:.1f}" stroke="{MEAS}" stroke-width="3" stroke-dasharray="8 5"/>')
    out.append(f'<text x="{x0 + w - 28}" y="{base + 7:.1f}" font-family="{MATH}" font-size="22" font-style="italic" '
               f'font-weight="bold" fill="{MEAS}">a</text>')
    return "\n".join(out)


def card(i, c, x, y):
    last = i == len(CARDS) - 1
    s = [f'<rect x="{x}" y="{y}" width="{CW}" height="{CH}" rx="12" fill="#FFFFFF" stroke="{NAVY}" '
         f'stroke-width="{5 if last else 2.5}"/>']
    s.append(f'<circle cx="{x + 34}" cy="{y + 36}" r="18" fill="{NAVY}"/>')
    s.append(f'<text x="{x + 34}" y="{y + 43}" text-anchor="middle" font-family="{SANS}" font-size="21" font-weight="bold" fill="#FFFFFF">{i + 1}</text>')
    s.append(f'<text x="{x + 62}" y="{y + 45}" font-family="{SANS}" font-size="25" font-weight="bold" fill="{INK}">{c["title"]}</text>')
    for k, line in enumerate(c["body"]):
        s.append(f'<text x="{x + 22}" y="{y + 84 + k * 26}" font-family="{SANS}" font-size="20" fill="{BODY}">{line}</text>')
    by, bh = y + 158, 52
    s.append(f'<rect x="{x + 14}" y="{by}" width="{CW - 28}" height="{bh}" rx="6" fill="{BAND}"/>')
    if c["eq"] is None:
        s.append(sparkline(x + 26, by + 4, CW - 52, bh - 8))
    else:
        s.append(f'<text x="{x + CW / 2}" y="{by + 33}" text-anchor="middle" font-family="{MATH}" font-size="21" fill="{INK}">{c["eq"]}</text>')
    out = c["out"]
    if last:
        s.append(f'<rect x="{x + 14}" y="{y + 220}" width="{CW - 28}" height="40" rx="8" fill="{NAVY}"/>')
        s.append(f'<text x="{x + CW / 2}" y="{y + 249}" text-anchor="middle" font-family="{SANS}" font-size="26" font-weight="bold" fill="#FFFFFF">{out}</text>')
    else:
        if out.endswith(", a"):
            out = out[:-1] + f'<tspan font-family="{MATH}" font-style="italic">a</tspan>'
        s.append(f'<text x="{x + CW / 2}" y="{y + 250}" text-anchor="middle" font-family="{SANS}" font-size="25" font-weight="bold" '
                 f'fill="{c.get("out_color", NAVY)}">{out}</text>')
    return "\n".join(s)


def arrow_head(x, y, direction):
    if direction == "right":
        pts = f"{x},{y} {x - 13},{y - 8} {x - 13},{y + 8}"
    else:
        pts = f"{x},{y} {x - 8},{y - 13} {x + 8},{y - 13}"
    return f'<polygon points="{pts}" fill="{NAVY}"/>'


def legend(y):
    items = [(MEAS, "Measured by us"), (NAVY, "Calculated"), (KNOWN, "Assumed or known")]
    widths = [len(t) * 10.5 + 44 for _, t in items]
    x = (W - sum(widths) - 40 * (len(items) - 1)) / 2
    s = []
    for (col, text), w in zip(items, widths):
        s.append(f'<rect x="{x}" y="{y - 17}" width="22" height="22" rx="4" fill="{col}"/>')
        s.append(f'<text x="{x + 32}" y="{y}" font-family="{SANS}" font-size="20" font-weight="bold" fill="{col}">{text}</text>')
        x += w + 40
    return "\n".join(s)


def main():
    s = [f'<svg xmlns="http://www.w3.org/2000/svg" width="{W}" height="{H}" viewBox="0 0 {W} {H}">',
         f'<rect width="{W}" height="{H}" fill="#FFFFFF"/>',
         f'<text x="{W / 2}" y="58" text-anchor="middle" font-family="{SANS}" font-size="40" font-weight="bold" fill="{NAVY}">'
         f'How We Sized the Battery</text>']
    k = 0
    for y in ROWS:
        for x in COLS:
            s.append(card(k, CARDS[k], x, y))
            k += 1
        for x in COLS[:-1]:
            ay = y + CH / 2
            s.append(f'<line x1="{x + CW + 8}" y1="{ay}" x2="{x + CW + GAP - 12}" y2="{ay}" stroke="{NAVY}" stroke-width="4"/>')
            s.append(arrow_head(x + CW + GAP - 4, ay, "right"))
    # Row 1 → row 2: from under card 3 back to the top of card 4.
    x3, x4 = COLS[2] + CW / 2, COLS[0] + CW / 2
    y1, y2 = ROWS[0] + CH + 6, ROWS[1] - 6
    mid = (y1 + y2) / 2
    s.append(f'<path d="M {x3} {y1} V {mid - 10} Q {x3} {mid} {x3 - 10} {mid} H {x4 + 10} Q {x4} {mid} {x4} {mid + 10} V {y2 - 10}" '
             f'fill="none" stroke="{NAVY}" stroke-width="4"/>')
    s.append(arrow_head(x4, y2, "down"))
    ly = ROWS[1] + CH + 48
    s.append(legend(ly))
    foot = (f"{var('m')} = 105 kg rider + chair · {var('r')} = 0.305 m · {var('N', 'd')} = 2 driven wheels · "
            f"{var('C', 'rr')} = 0.002 · {var('η')} = 0.75 · {var('ω', 'w')} = 16.2 rad/s (155 rpm, top speed) · "
            f"{var('V')} = 48 V · DoD = 80%")
    s.append(f'<text x="{W / 2}" y="{ly + 36}" text-anchor="middle" font-family="{SANS}" font-size="17" fill="{KNOWN}">{foot}</text>')
    s.append("</svg>")
    Path(__file__).with_name("battery-diagram.svg").write_text("\n".join(s), encoding="utf-8")


if __name__ == "__main__":
    main()
