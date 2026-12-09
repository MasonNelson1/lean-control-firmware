import sys, re, os
import probe, twin_core as tc
SRC = os.path.join(os.path.dirname(os.path.abspath(__file__)), "src_d")
if not os.path.isdir(SRC):  # a copy of this checkout's src/ with Option D switched on
    import shutil
    shutil.copytree(os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "..", "src"), SRC)
    o = os.path.join(SRC, "options.h")
    open(o, "w").write(open(o).read().replace("D_INTENT = false;", "D_INTENT = true;"))
H = os.path.join(SRC, "lean_intent.h"); ORIG = open(H).read()
def build(**kw):
    t = ORIG
    names = {"fg":"forwardGainInPerMS2","lg":"lateralGainInPerMS2","yg":"yawGainInPerRadS","hz":"bodyHz","z":"bodyDamping"}
    for k,v in kw.items():
        t, n = re.subn(rf"(float {names[k]} = )[0-9.]+f;", rf"\g<1>{v}f;", t); assert n==1, k
    import shutil, hashlib
    tag = hashlib.md5(repr(sorted(kw.items())).encode()).hexdigest()[:8]
    d = SRC + "_" + tag
    if not os.path.isdir(d): shutil.copytree(SRC, d)
    open(os.path.join(d, "lean_intent.h"), "w").write(t)
    probe.EXE = tc.build(src=d, quiet=True)
if __name__=="__main__":
    kind = sys.argv[1]; key = {"turn":"Kx","launch":"Ky","brake":"Ky"}[kind]; gk = {"turn":"lg","launch":"fg","brake":"fg"}[kind]
    hz, z = sys.argv[4], sys.argv[5]
    bodies=[float(b) for b in sys.argv[3].split(",")]
    res={}
    for g in sys.argv[2].split(","):
        build(**{gk: g, "hz": hz, "z": z}); print(g, probe.EXE, file=sys.stderr)
        for b in bodies:
            res[(g,b)] = probe.run(kind, 0.0, {key: b})
    for b in bodies:
        print(f"--- D on, {kind}, rider.{key}={b}, D body {hz} Hz z {z}")
        for g in sys.argv[2].split(","):
            a,x,y=res[(g,b)]; print(f"  D gain {g}: wobble {a:.4f}  {x:.3f}  {y:.3f}")
    open(H,"w").write(ORIG)
    