"""Scan every live + SD log for straight-line forward launches; report best accel per log."""
import glob, os, sys

C = 74.75 * 0.0254  # wheel circumference, m
K = C / 60.0        # RPM -> m/s


def rows_live(path):
    idx = None
    for line in open(path, encoding='utf8', errors='replace'):
        p = line.rstrip('\n').split(',')
        if p and p[0] == 'host_time':
            idx = (p.index('time_ms'), p.index('leftActualRPM'), p.index('rightActualRPM'), p.index('mode'), len(p))
            continue
        if idx is None or len(p) != idx[4]:
            continue
        try:
            yield int(p[idx[0]]), float(p[idx[1]]), float(p[idx[2]]), p[idx[3]], p[0]
        except ValueError:
            pass


def rows_sd(path):
    idx = None
    for line in open(path, encoding='utf8', errors='replace'):
        p = line.rstrip('\n').split(',')
        if p and p[0] == 'time_ms':
            idx = (0, p.index('rpmL'), p.index('rpmR'), p.index('mode'), len(p))
            continue
        if idx is None or len(p) != idx[4]:
            continue
        try:
            yield int(p[0]), float(p[idx[1]]), float(p[idx[2]]), p[idx[3]], ''
        except ValueError:
            pass


def scan(rows):
    """Split into segments on time reset/gap; find best straight forward accel."""
    seg = []
    out = []
    last_t = None

    def flush():
        if len(seg) > 20:
            out.extend(analyse(seg))
        seg.clear()

    for t, l, r, mode, host in rows:
        if last_t is not None and (t < last_t or t - last_t > 400):
            flush()
        if last_t is not None and t == last_t:
            continue
        seg.append((t, l, r, host))
        last_t = t
    flush()
    return out


def analyse(seg):
    res = []
    n = len(seg)
    j = 0
    for i in range(n):
        t0, l0, r0, h0 = seg[i]
        # window ~1.0 s
        while j < n and seg[j][0] - t0 < 1000:
            j += 1
        if j >= n:
            break
        t1, l1, r1, _ = seg[j]
        if t1 - t0 > 1200:
            continue
        # straight & forward over the whole window; both wheels agree
        ok = True
        for k in range(i, j + 1):
            _, lk, rk, _ = seg[k]
            if lk < -5 or rk < -5 or abs(lk - rk) > 15 + 0.15 * max(abs(lk), abs(rk)):
                ok = False
                break
            if abs(lk) > 250 or abs(rk) > 250:
                ok = False
                break
        if not ok:
            continue
        v0 = (l0 + r0) / 2 * K
        v1 = (l1 + r1) / 2 * K
        a = (v1 - v0) / ((t1 - t0) / 1000)
        res.append((a, t0, v0, v1, h0))
    # also peak speed in segment
    return res


def summarise(path, results):
    if not results:
        return None
    results.sort(reverse=True)
    best = results[0]
    return best


files = sorted(glob.glob('logs/live/2026-*.csv')) + sorted(glob.glob('logs/sd/LEAN*.csv'))
files = [f for f in files if not f.endswith('.tap.csv')]
allres = []
for f in files:
    gen = rows_live(f) if 'live' in f else rows_sd(f)
    res = scan(gen)
    peakv = 0
    if res:
        res.sort(reverse=True)
        a, t0, v0, v1, h0 = res[0]
        print(f"{os.path.basename(f):28s} best1s={a:5.2f} m/s2 at t={t0} host={h0} {v0:.2f}->{v1:.2f} m/s  n={len(res)}")
        for x in res[:3]:
            allres.append((x[0], os.path.basename(f)) + x[1:])
    else:
        print(f"{os.path.basename(f):28s} no straight launches")
    sys.stdout.flush()

print('\nTOP 15 overall (1 s windows, straight, forward):')
allres.sort(reverse=True)
seen = set()
for a, f, t0, v0, v1, h0 in allres[:15]:
    print(f"{a:5.2f} m/s2  {f}  t={t0} {h0}  {v0:.2f}->{v1:.2f} m/s")
