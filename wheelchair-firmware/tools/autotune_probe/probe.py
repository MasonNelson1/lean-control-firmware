import sys, os, json, statistics, math
TOOLS = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..")
sys.path.insert(0, TOOLS)
import twin_core as tc, twin
plant, rider, _ = twin.params()
EXE = tc.build(quiet=True)

def scn(intent, lead, dur, settings, riderov, seed=1):
    lines = ["K,3.69"] + [f"P,{k},{v}" for k, v in settings.items()]
    for k, v in plant["params"].items():
        if "." in k:
            b, r = k.split(".")
            if int(r) == 0: lines.append(f"A,{b},{v}")
        else: lines.append(f"A,{k},{v}")
    for k, v in plant["fixed"].items(): lines.append(f"A,{k},{v}")
    rp = dict(rider["mason"]); rp.update(riderov)
    for k in ("Kx","wx","zx","Ky","wy","zy","d"): lines.append(f"B,{k},{rp[k]}")
    lines += ["B,neutralX,0.0","B,neutralY,-2.65","B,load,1000","B,noise,2"]
    if lead: lines.append(f"L,{lead[0]},{lead[1]},8")
    if lead and len(lead) > 2: lines.append(f"S,{lead[1]},{lead[2]}")
    for t, dx, dy in intent: lines.append(f"I,{t},{dx},{dy}")
    lines += [f"E,{dur}", f"R,{seed}"]
    return "\n".join(lines) + "\n"

def hp_std(xs, n=20):
    # deviation from a 100 ms-window... use 0.5 s moving average (100 ticks) as the 'intended' level
    out=[]; w=100
    for i in range(w, len(xs)):
        m = sum(xs[i-w:i])/w; out.append(xs[i]-m)
    return statistics.pstdev(out) if out else float('nan')

def run(kind, gain, riderov):
    if kind == "turn":
        # rolling ~1.5 m/s, then hold a steady right lean + forward lean for 8 s
        intent = [(0, 1.2, 1.2), (8, 1.2, 1.2)]
        s = scn(intent, (1.4, 1.5), 8, {"turnComp": gain}, riderov)
        rows = twin.run_sim(EXE, s)
        r = [x for x in rows if x["t"] > 1.5]
        return hp_std([x["turn"] for x in r]), statistics.mean(abs(x["v"]) for x in r), statistics.mean(x["turn"] for x in r)
    if kind == "launch":
        # from standstill: one steady forward lean for 4 s
        intent = [(0, 0, 0), (0.3, 0, 1.0), (5, 0, 1.0)]
        s = scn(intent, None, 5, {"launchComp": gain}, riderov)
        rows = twin.run_sim(EXE, s); r = [x for x in rows if 0.5 < x["t"] < 5]
        return hp_std([x["speed"] for x in r]), max(x["v"] for x in r), 0
    if kind == "brake":
        # rolling 2.5 m/s, then lean back and hold it
        intent = [(0, 0, 1.9), (0.2, 0, -0.9), (3, 0, -0.9)]
        s = scn(intent, (1.9, 2.5), 3, {"brakeComp": gain}, riderov)
        rows = twin.run_sim(EXE, s); r = [x for x in rows if 0.2 < x["t"] < 3]
        # stop time and how much the speed command climbs back while braking
        ts = next((x["t"] for x in r if abs(x["v"]) < 0.1), float('nan'))
        minspeed=1e9; rebound=0
        for x in r:
            if x["v"] < 0.2: break
            minspeed=min(minspeed,x["speed"]); rebound=max(rebound,x["speed"]-minspeed)
        return rebound, ts, 0

if __name__ == "__main__":
  kind = sys.argv[1]; key = {"turn":"Kx","launch":"Ky","brake":"Ky"}[kind]
  gains = [float(g) for g in sys.argv[2].split(",")]
  for body in [float(b) for b in sys.argv[3].split(",")]:
    print(f"--- {kind}: rider.{key}={body}")
    for g in gains:
        a,b,c = run(kind, g, {key: body})
        print(f"  gain {g:5.2f}: wobble {a:.4f}  {b:.3f}  {c:.3f}")
