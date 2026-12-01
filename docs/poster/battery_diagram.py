"""Poster diagram: how the battery was sized (CDR sections 7.1 and 12.3).

Writes battery-diagram.svg next to this file. Render to PNG with Edge:
  msedge --headless --screenshot=battery-diagram.png --window-size=1280,700
         --force-device-scale-factor=3 file:///.../battery-diagram.svg
Every number here is from the CDR (2026-11-30 working copy).
"""
import math
import random
from pathlib import Path

NAVY = "#2E3192"
INK = "#222222"
BODY = "#3A3A3A"
BAND = "#EEF0F8"
RULE = "#C9CCE3"
RED = "#C8473C"
SANS = "Arial, Helvetica, sans-serif"
MATH = "'Cambria Math', Cambria, 'Times New Roman', serif"

W, H = 1280, 700
CW, CH, GAP, M = 380, 270, 50, 20
ROWS = (20, 350)
COLS = (M, M + CW + GAP, M + 2 * (CW + GAP))


def sub(s):
    return f'<tspan baseline-shift="sub" font-size="68%">{s}</tspan>'


def sup(s):
    return f'<tspan baseline-shift="super" font-size="68%">{s}</tspan>'


def it(s):
    return f'<tspan font-style="italic">{s}</tspan>'


CARDS = [
    dict(title="Measure the players",
         body=["Phones on chairs in real games", "recorded acceleration. We cut",
               "crash spikes, averaged the rest."],
         eq=None,
         out="average game acceleration"),
    dict(title="Measure the wheel",
         body=["We hung a Windex bottle from a", "rope wound around a wheel and",
               "timed its fall in slow motion."],
         eq=f"{it('I')}{sub('w')} = {it('m')}{it('r')}{sup('2')}( {it('g')}{it('t')}{sup('2')} / 2{it('h')} − 1 )",
         out="0.17 kg·m² per wheel"),
    dict(title="Model the chair",
         body=["Newton's laws for a 105 kg", "rider and chair give the",
               "torque each wheel needs."],
         eq=(f"{it('τ')}{sub('w')} = ({it('m')}{it('r')} / {it('N')}{sub('d')})({it('a')} + {it('C')}{sub('rr')}{it('g')})"
             f" + {it('I')}{sub('w')}{it('a')} / {it('r')}"),
         out="≈ 12 N·m per wheel"),
    dict(title="Find the power",
         body=["Torque × wheel speed, as if at", "full speed the whole time, with",
               "25% lost in the drivetrain."],
         eq=f"{it('P')} = 2{it('τ')}{sub('w')}{it('ω')}{sub('w')} / {it('η')} = 2(12.1)(16.2) / 0.75",
         out="≈ 522 W"),
    dict(title="Find the current",
         body=["Divide power by the battery",
               "voltage, then round up for margin."],
         eq=f"{it('I')}{sub('avg')} = {it('P')} / {it('V')} = 522 W / 48 V ≈ 10.9 A",
         out="≈ 12 A average"),
    dict(title="Size the battery",
         body=["Two hours at 12 A, using only", "80% of the pack so it's never",
               "drained flat."],
         eq=f"{it('C')} = {it('t')}{it('I')}{sub('avg')} / DoD = (2 h)(12 A) / 0.8",
         out="30 Ah at 48 V"),
]


def sparkline(x0, y0, w, h):
    """Spiky acceleration trace, crash spikes in red, navy average line."""
    rnd = random.Random(7)
    n = 80
    base = y0 + h * 0.62
    pts, spikes = [], {20, 21, 54, 55}
    for i in range(n):
        x = x0 + (w - 52) * i / (n - 1)
        if i in spikes:
            y = y0 + 2 + rnd.random() * 4
        else:
            y = base + math.sin(i * 0.7) * h * 0.16 + (rnd.random() - 0.5) * h * 0.28
        pts.append((x, y))
    out = []
    path = " ".join(f"{x:.1f},{y:.1f}" for x, y in pts)
    out.append(f'<polyline points="{path}" fill="none" stroke="#9A9A9A" stroke-width="2" stroke-linejoin="round"/>')
    for i in sorted(spikes):
        if i - 1 not in spikes:
            seg = pts[i - 1:i + 3]
            p = " ".join(f"{x:.1f},{y:.1f}" for x, y in seg)
            out.append(f'<polyline points="{p}" fill="none" stroke="{RED}" stroke-width="2.6" stroke-linejoin="round"/>')
            out.append(f'<text x="{seg[1][0] + 16:.1f}" y="{y0 + 12:.1f}" font-family="{SANS}" font-size="15" fill="{RED}">crash</text>')
    out.append(f'<line x1="{x0}" y1="{base:.1f}" x2="{x0 + w - 52}" y2="{base:.1f}" stroke="{NAVY}" stroke-width="2.6" stroke-dasharray="7 5"/>')
    out.append(f'<text x="{x0 + w - 44}" y="{base + 5:.1f}" font-family="{SANS}" font-size="16" font-weight="bold" fill="{NAVY}">avg</text>')
    return "\n".join(out)


def card(i, c, x, y):
    last = i == len(CARDS) - 1
    fill, txt, body, band, outc = (NAVY, "#FFFFFF", "#E6E8F5", "#4649A8", "#FFFFFF") if last else \
        ("#FFFFFF", INK, BODY, BAND, NAVY)
    s = [f'<rect x="{x}" y="{y}" width="{CW}" height="{CH}" rx="12" fill="{fill}" stroke="{NAVY}" stroke-width="2.5"/>']
    cfill, ctext = ("#FFFFFF", NAVY) if last else (NAVY, "#FFFFFF")
    s.append(f'<circle cx="{x + 34}" cy="{y + 36}" r="18" fill="{cfill}"/>')
    s.append(f'<text x="{x + 34}" y="{y + 43}" text-anchor="middle" font-family="{SANS}" font-size="21" font-weight="bold" fill="{ctext}">{i + 1}</text>')
    s.append(f'<text x="{x + 62}" y="{y + 45}" font-family="{SANS}" font-size="25" font-weight="bold" fill="{txt}">{c["title"]}</text>')
    for k, line in enumerate(c["body"]):
        s.append(f'<text x="{x + 22}" y="{y + 84 + k * 26}" font-family="{SANS}" font-size="20" fill="{body}">{line}</text>')
    by, bh = y + 158, 52
    s.append(f'<rect x="{x + 14}" y="{by}" width="{CW - 28}" height="{bh}" rx="6" fill="{band}"/>')
    if c["eq"] is None:
        s.append(sparkline(x + 26, by + 4, CW - 52, bh - 8))
    else:
        s.append(f'<text x="{x + CW / 2}" y="{by + 33}" text-anchor="middle" font-family="{MATH}" font-size="21" fill="{txt}">{c["eq"]}</text>')
    s.append(f'<text x="{x + CW / 2}" y="{y + 250}" text-anchor="middle" font-family="{SANS}" font-size="25" font-weight="bold" fill="{outc}">{c["out"]}</text>')
    return "\n".join(s)


def arrow_head(x, y, direction):
    if direction == "right":
        pts = f"{x},{y} {x - 13},{y - 8} {x - 13},{y + 8}"
    else:
        pts = f"{x},{y} {x - 8},{y - 13} {x + 8},{y - 13}"
    return f'<polygon points="{pts}" fill="{NAVY}"/>'


def main():
    s = [f'<svg xmlns="http://www.w3.org/2000/svg" width="{W}" height="{H}" viewBox="0 0 {W} {H}">',
         f'<rect width="{W}" height="{H}" fill="#FFFFFF"/>']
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
    foot = (f"Assumptions: {it('m')} = 105 kg rider + chair · {it('r')} = 0.305 m · {it('N')}{sub('d')} = 2 driven wheels · "
            f"{it('C')}{sub('rr')} = 0.002 · {it('η')} = 0.75 · {it('ω')}{sub('w')} = 16.2 rad/s (155 rpm, top speed) · DoD = 80%")
    s.append(f'<text x="{W / 2}" y="{H - 22}" text-anchor="middle" font-family="{SANS}" font-size="17" fill="#555555">{foot}</text>')
    s.append("</svg>")
    Path(__file__).with_name("battery-diagram.svg").write_text("\n".join(s), encoding="utf-8")


if __name__ == "__main__":
    main()
