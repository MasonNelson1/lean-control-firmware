"""A small chair and rider doing isolating reps, written as tap-log lines, for the tests
and for rehearsing the Tune panel (pitwall.py's replay feeds it to a fake live CSV).

It is the 12/08 study's simulator (lean_comp_fit.simulate) cut down to held leans:
the rider holds a constant intent through each rep, the body is thrown by the chair's
acceleration with a known gain through a first-order lag, the firmware takes the
compensation off with the gain in force, and the wheels follow the command after a
delay and a motor lag. A small random disturbance on the wheels (the floor, the motor
loop) keeps the chair from being perfectly smooth, so the throw shows in the CoP.

This is NOT the twin and does not reproduce the court's pulsing (docs/AUTO-TUNE-ROUTINE.md:
nothing does yet). It checks that the reps are found, and that the residual has the
right sign for a known body, not that the gains it lands on are right for a person.
"""

import random

from .reps import L

HEADER = ("host_time,time_ms,F,B,L,R,total,userWeight,speed,turn,leftTargetRPM,rightTargetRPM,"
          "leftSmoothedRPM,rightSmoothedRPM,stopped,leftActualRPM,rightActualRPM,leftBoostCurrent,"
          "rightBoostCurrent,mode")


def script(kind, reps=4):
    """[(duration s, y intent, x intent)] for `reps` reps of a move, alternating sides."""
    out = [(2.0, 0.0, 0.0)]
    for r in range(reps):
        side = 1.0 if r % 2 == 0 else -1.0
        if kind == "turn":
            out += [(2.5, 1.2, 0.0), (8.0, 0.9, -1.3 * side), (3.0, 0.0, 0.0), (2.0, -1.2, 0.0), (2.0, 0.0, 0.0)]
        elif kind == "brake":
            out += [(3.5, 1.6, 0.0), (3.0, -1.3, 0.0), (2.0, 0.0, 0.0)]
        elif kind == "launch":
            out += [(4.0, 1.0, 0.0), (2.5, 0.0, 0.0), (2.5, -1.2, 0.0), (2.0, 0.0, 0.0)]
        elif kind == "spin":
            out += [(1.5, 0.0, -2.0 * side), (2.0, 0.0, 0.0)]
        else:
            raise ValueError(kind)
    return out


def simulate(kind="turn", body=(0.4, 0.25, 0.5), comp=(0.2, 0.2, 0.235), reps=4, body_tau=0.12, drop=0.0,
             noise=0.02, disturb=0.15, seed=3, t0_ms=10000, clock0=12 * 3600.0, runaway_gain=None):
    """Tap lines (header first). body/comp = (brake, launch, turn) gains, in per m/s^2.
    disturb: m/s of random wheel-speed disturbance (each wheel, 0.3 s correlation)."""
    rng = random.Random(seed)
    cb, cl, ct = body
    kb, kl, kt = comp
    dt, delay_steps = 0.005, 20
    reach, vmax, wmax = 1.8, 3.0, 2.0
    plan = script(kind, reps)
    yb = xb = 0.0
    v = w = 0.0
    a_true = 0.0
    queue = [(0.0, 0.0)] * delay_steps
    a_filt = 0.0
    last_v = 0.0
    dv_n = dw_n = 0.0
    lines = [HEADER]
    t = 0.0
    n = 0
    for dur, yi, xi in plan:
        end = t + dur
        while t < end:
            # disturbance: a slow random walk pulled back to zero
            dv_n += dt / 0.3 * (-dv_n) + rng.gauss(0.0, disturb * (2 * dt / 0.3) ** 0.5)
            dw_n += dt / 0.3 * (-dw_n) + rng.gauss(0.0, disturb * (2 * dt / 0.3) ** 0.5)
            alat = v * w
            target_b = cb * (-a_true) if a_true < 0 else -cl * a_true
            yb += dt / body_tau * (target_b - yb)
            xb += dt / body_tau * (ct * alat - xb)
            y = yi + yb + rng.gauss(0.0, noise)
            x = xi + xb + rng.gauss(0.0, noise)
            if n % 4 == 0:
                fdt = 4 * dt
                a_filt += fdt / (L.FILTER_TAU_S + fdt) * ((v - last_v) / fdt - a_filt)
                last_v = v
            f = L.fade(v)
            brake_shift = min(kb * min(max(-a_filt, 0.0), L.MAX_BELIEVED) * f, 1.0)
            launch_shift = min(kl * min(max(a_filt, 0.0), L.MAX_BELIEVED), 1.0)
            lat_shift = max(-1.0, min(1.0, -kt * alat * f))
            y_used = y - brake_shift + launch_shift
            x_used = x + lat_shift
            speed_cmd = max(-1.0, min(1.0, y_used / reach))
            turn_cmd = max(-1.0, min(1.0, -x_used / reach))
            queue.append((speed_cmd, turn_cmd))
            sc, tc = queue.pop(0)
            v_target = sc * vmax if sc > 0 else sc * vmax * 0.5
            dv = (v_target + dv_n * (1 if abs(v) > 0.2 else 0) - v) / 0.15 * dt
            dv = max(-3.0 * dt, min(3.0 * dt, dv))
            a_true = dv / dt
            v += dv
            w += (tc * wmax + dw_n * (1 if abs(v) > 0.2 else 0.3) - w) / 0.15 * dt
            if n % 10 == 0:
                ms = t0_ms + int(round(t * 1000))
                clock = clock0 + t
                stamp = f"{int(clock // 3600):02d}:{int(clock % 3600 // 60):02d}:{clock % 60:06.3f}"
                rpm = v / L.MPS_PER_RPM
                half = w * L.TRACK_M / 2 / L.MPS_PER_RPM
                out = [f"{stamp},{ms},0,0,0,0,1000,650,{speed_cmd:.4f},{turn_cmd:.4f},0,0,0,0,0,"
                       f"{rpm - half:.2f},{rpm + half:.2f},0,0,LEAN",
                       f"{stamp},DBG COP {ms} {x:.2f} {y:.2f} {x:.2f} {y:.2f} 1000"]
                if abs(v) > L.FADE_START_MS:
                    out.append(f"{stamp},DBG SLIP {ms} {w:.2f} {w:.2f} {w:.2f} 0 0 0.00 0.00 0.0 0.0")
                lines.extend(l for l in out if rng.random() >= drop)
            t += dt
            n += 1
    return lines


def simulate_still(script, body=(0.4, 0.25, 0.5), body_tau=0.12, sway=0.1, noise=0.02, drop=0.25, seed=5,
                   t0_ms=10000, clock0=12 * 3600.0, lead_s=3.0, tail_s=3.0):
    """The REMOTE sit-still run (remote.Script) as tap lines: the wheels follow the script's
    targets through a 0.15 s motor lag, the rider sits still (a slow sway) and the body is
    thrown by the chair's acceleration with the given gains. For testing the still fit on
    the real script, and for rehearsing the run on the page (pitwall.py replay)."""
    rng = random.Random(seed)
    cb, cl, ct = body
    dt = 0.005
    yb = xb = 0.0
    v = w = 0.0
    a_true = 0.0
    a_filt = 0.0
    last_v = 0.0
    ys = xs = 0.0
    lines = [HEADER]
    total = lead_s + script.duration + tail_s
    n = 0
    t = 0.0
    while t < total:
        vt, wt = script.target(t - lead_s) if t >= lead_s else (0.0, 0.0)
        dv = (vt - v) / 0.15 * dt
        a_true = dv / dt
        v += dv
        w += (wt - w) / 0.15 * dt
        alat = v * w
        target_b = cb * (-a_true) if a_true < 0 else -cl * a_true
        yb += dt / body_tau * (target_b - yb)
        xb += dt / body_tau * (ct * alat - xb)
        ys += dt / 1.0 * (rng.gauss(0.0, sway * 3) - ys)
        xs += dt / 1.0 * (rng.gauss(0.0, sway * 3) - xs)
        y = ys + yb + rng.gauss(0.0, noise)
        x = xs + xb + rng.gauss(0.0, noise)
        if n % 4 == 0:
            fdt = 4 * dt
            a_filt += fdt / (L.FILTER_TAU_S + fdt) * ((v - last_v) / fdt - a_filt)
            last_v = v
        if n % 10 == 0:
            ms = t0_ms + int(round(t * 1000))
            clock = clock0 + t
            stamp = f"{int(clock // 3600):02d}:{int(clock % 3600 // 60):02d}:{clock % 60:06.3f}"
            rpm = v / L.MPS_PER_RPM
            half = w * L.TRACK_M / 2 / L.MPS_PER_RPM
            out = [f"{stamp},{ms},0,0,0,0,1000,650,0.0000,0.0000,0,0,0,0,0,{rpm - half:.2f},{rpm + half:.2f},0,0,REMOTE",
                   f"{stamp},DBG COP {ms} {x:.2f} {y:.2f} {x:.2f} {y:.2f} 1000"]
            if abs(v) > L.FADE_START_MS:
                out.append(f"{stamp},DBG SLIP {ms} {w:.2f} {w:.2f} {w:.2f} 0 0 0.00 0.00 0.0 0.0")
            lines.extend(l for l in out if rng.random() >= drop)
        t += dt
        n += 1
    return lines
