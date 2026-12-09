from load import load
import sys, statistics
sg=lambda x:1 if x>0 else (-1 if x<0 else 0)
out=[]
for n in ["LEAN0015","LEAN0018","LEAN0019","LEAN0022","LEAN0024"]:
    R=[r for r in load(n) if r['mode']=='LEAN']
    # torque per wheel: motor * sign(duty)
    tq=lambda r,s: r['motor'+s]*sg(r['duty'+s])
    i=0
    while i<len(R)-10:
        # episode: both wheels |v|<3 for >=0.25 s with mean torque magnitude rising
        if abs(R[i]['rpmL'])<3 and abs(R[i]['rpmR'])<3:
            j=i
            while j<len(R) and abs(R[j]['rpmL'])<3.5 and abs(R[j]['rpmR'])<3.5: j+=1
            dur=(R[j-1]['time_ms']-R[i]['time_ms'])/1000
            if dur>=0.25 and j<len(R)-3:
                # did it break away (next rows move)? and max sustained torque during stuck
                tm=[(tq(R[k],'L')+tq(R[k],'R'))/2 for k in range(i,j)]
                after=(R[min(j+5,len(R)-1)]['rpmL']+R[min(j+5,len(R)-1)]['rpmR'])/2
                # torque just before breakaway (last 3 rows), signed towards motion after
                pre=statistics.mean(tm[-3:])*sg(after)
                before=(R[max(i-10,0)]['rpmL']+R[max(i-10,0)]['rpmR'])/2
                rev= sg(before)!=0 and sg(before)!=sg(after) and abs(before)>5
                if abs(after)>3:
                    out.append((n,R[i]['time_ms']/1000,dur,pre,rev,before,after))
            i=j+1
        else: i+=1
for o in out: print('%s t=%7.2f stuck %.2fs breakaway mean torque %5.1f A  reversal=%d (v before %5.1f after %5.1f)'%o)
rv=[o[3] for o in out if o[4]]; st=[o[3] for o in out if not o[4]]
print('reversals: n=%d median %.1f A ; same-direction restarts: n=%d median %.1f A'%(len(rv),statistics.median(rv) if rv else 0,len(st),statistics.median(st) if st else 0))
print('stuck time reversals median %.2f s'%statistics.median([o[2] for o in out if o[4]]))
