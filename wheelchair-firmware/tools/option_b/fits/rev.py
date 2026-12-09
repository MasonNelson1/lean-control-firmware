from load import load
import sys
# Reversal events: mean target goes from >= +8 to <= -5. Measure the chain.
def first(R,i0,cond,maxi=200):
    for j in range(i0,min(len(R),i0+maxi)):
        if cond(R[j]): return j
    return None
for n in sys.argv[1:]:
    R=load(n)
    i=1
    while i<len(R):
        r=R[i]
        tm=lambda r:(r['targetL']+r['targetR'])/2
        sm=lambda r:(r['sentL']+r['sentR'])/2
        vm=lambda r:(r['rpmL']+r['rpmR'])/2
        if r['mode']=='LEAN' and tm(r)<=-5 and vm(r)>=10:
            # ask reversed while rolling forward
            t0=r['time_ms']
            js=first(R,i,lambda q:sm(q)<=0)
            jw=first(R,i,lambda q:vm(q)<=3)
            jz=first(R,jw,lambda q:vm(q)<=-3) if jw else None
            jb=first(R,i,lambda q:vm(q)<=-15.7,300)
            g=sum(1 for q in R[i:(jz or i+50)] if q['guardL'] or q['guardR'])
            f=lambda j:'%5.2f'%((R[j]['time_ms']-t0)/1000) if j else ' none'
            print(n,'t=%7.2f v0=%5.1f ask=%6.1f | sent<=0 %s  wheel<=3 %s  wheel<=-3 %s  back0.5 %s | guard rows %d  minask %.1f'%(t0/1000,vm(r),tm(r),f(js),f(jw),f(jz),f(jb),g,min(tm(q) for q in R[i:i+60])))
            i=(jb or jz or i+50)+20
        else: i+=1
