from load import load
import statistics
sg=lambda x:1 if x>0 else -1
for n in ["LEAN0018","LEAN0019","LEAN0022","LEAN0024"]:
    R=[r for r in load(n) if r['mode']=='LEAN']
    # steady straight: both wheels same speed within 2, |accel| small
    rat=[];dL=[];dR=[]
    for i in range(3,len(R)-3):
        a,b=R[i-3],R[i+3]
        vL,vR=R[i]['rpmL'],R[i]['rpmR']
        if abs(vL-vR)>2 or min(abs(vL),abs(vR))<20 or vL*vR<0: continue
        if abs(b['rpmL']-a['rpmL'])>2 or abs(b['rpmR']-a['rpmR'])>2: continue
        IL=R[i]['motorL']; IR=R[i]['motorR']
        if IL>0.5 and IR>0.5: rat.append(IL/IR); dL.append(IL); dR.append(IR)
    # reversal lag: wheel zero-crossing times in straight reversals
    lags=[]
    for i in range(1,len(R)):
        for s in 'L':
            pass
    zc={'L':[], 'R':[]}
    for s in 'LR':
        for i in range(1,len(R)):
            p,q=R[i-1]['rpm'+s],R[i]['rpm'+s]
            if p>=3 and q<3 or p<=-3 and q>-3: zc[s].append((R[i]['time_ms'],sg(p)))
    for t,d in zc['L']:
        m=[t2-t for t2,d2 in zc['R'] if d2==d and abs(t2-t)<300]
        if m: lags.append(min(m,key=abs))
    if rat:
        print('%s steady straight n=%d  IL median %.2f A  IR %.2f A  ratio L/R median %.2f | reversal R minus L crossing (ms): n=%d median %d  IQR %d..%d'%(n,len(rat),statistics.median(dL),statistics.median(dR),statistics.median(rat),len(lags),statistics.median(lags) if lags else 0,*(statistics.quantiles(lags,n=4)[::2] if len(lags)>3 else (0,0))))
