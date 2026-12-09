from load import load
import sys
# How well do the wheels follow the SENT command (the VESC layer), vs the TARGET (the ask)?
for n in ["LEAN0018","LEAN0019","LEAN0024"]:
    R=[r for r in load(n) if r['mode']=='LEAN']
    def series(f): return [f(r) for r in R]
    hdS=series(lambda r:(r['sentL']-r['sentR'])/2); hdT=series(lambda r:(r['targetL']-r['targetR'])/2)
    hdM=series(lambda r:(r['rpmL']-r['rpmR'])/2)
    mS=series(lambda r:(r['sentL']+r['sentR'])/2); mT=series(lambda r:(r['targetL']+r['targetR'])/2); mM=series(lambda r:(r['rpmL']+r['rpmR'])/2)
    def best(a,b):
        res=[]
        for lag in range(0,40):
            e=[(a[i]-b[i+lag])**2 for i in range(len(a)-lag)]
            res.append((sum(e)/len(e),lag))
        m=min(res); return m[1]*21, m[0]**0.5
    print(n,'DIFF target->sent lag %dms rms %.1f | sent->wheel lag %dms rms %.1f | MEAN target->sent %dms %.1f | sent->wheel %dms %.1f'%(*best(hdT,hdS),*best(hdS,hdM),*best(mT,mS),*best(mS,mM)))
    # peak hd target vs measured during pivots
    print('  max |hd| target %.0f sent %.0f measured %.0f RPM'%(max(map(abs,hdT)),max(map(abs,hdS)),max(map(abs,hdM))))
