from fit import lsq, sgn
from load import load
import sys
files=sys.argv[1:] or ["LEAN0018","LEAN0019","LEAN0022","LEAN0024"]
H=2
X=[];y=[];Xm=[];ym=[]
for n in files:
    R=[r for r in load(n) if r['mode']=='LEAN']
    for i in range(H,len(R)-H):
        dt=(R[i+H]['time_ms']-R[i-H]['time_ms'])/1000
        if dt<=0 or dt>0.12: continue
        vL,vR=R[i]['rpmL'],R[i]['rpmR']
        if abs(vL)<4 or abs(vR)<4: continue  # torque sign ambiguous near 0
        IL=sum(R[j]['motorL'] for j in range(i-H,i+1))/(H+1)*sgn(vL)
        IR=sum(R[j]['motorR'] for j in range(i-H,i+1))/(H+1)*sgn(vR)
        hd=(vL-vR)/2; m=(vL+vR)/2
        ahd=((R[i+H]['rpmL']-R[i+H]['rpmR'])-(R[i-H]['rpmL']-R[i-H]['rpmR']))/2/dt
        am=((R[i+H]['rpmL']+R[i+H]['rpmR'])-(R[i-H]['rpmL']+R[i-H]['rpmR']))/2/dt
        if abs(hd)>8 and abs(m)<abs(hd):  # pivot-ish
            X.append([(IL-IR)/2,sgn(hd),hd]); y.append(ahd)
        Xm.append([(IL+IR)/2,(IL-IR)/2,sgn(m),m,sgn(hd),hd]); ym.append(am)
w,r,s=lsq(X,y); print('pivot n=%d k=%.2f RPM/s per A(half-diff) c=%.1f b=%.3f resid %.1f/%.1f'%(len(y),*w,r,s))
