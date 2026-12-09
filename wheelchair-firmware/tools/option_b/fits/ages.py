from load import *
import collections
for n in ["LEAN0018","LEAN0022","LEAN0024","LEAN0025"]:
    R=load(n)
    dts=collections.Counter(int(R[i+1]['time_ms']-R[i]['time_ms']) for i in range(len(R)-1))
    ages=collections.Counter(int(r['ageL']) for r in R if r['mode']!='DISARM' or True)
    modes=collections.Counter(r['mode'] for r in R)
    print(n,len(R),dict(dts.most_common(5)),modes)
    print(' ageL',sorted(ages.items())[:30])
    # rpm update cadence: how often rpmL changes
    ch=[R[i]['time_ms'] for i in range(1,len(R)) if R[i]['rpmL']!=R[i-1]['rpmL']]
    g=collections.Counter(int(ch[i+1]-ch[i]) for i in range(len(ch)-1))
    print(' rpm change gaps',g.most_common(8))
