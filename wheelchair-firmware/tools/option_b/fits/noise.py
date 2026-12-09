from load import load
import statistics, collections
for n in ["LEAN0018","LEAN0022","LEAN0024"]:
    R=[r for r in load(n) if r['mode']=='LEAN']
    for s in 'LR':
        # new frames only
        fr=[(R[0]['time_ms'],R[0]['rpm'+s])]
        for r in R[1:]:
            if r['rpm'+s]!=fr[-1][1]: fr.append((r['time_ms'],r['rpm'+s]))
        d2=[];big=0;tot=0;lowd=[]
        for i in range(1,len(fr)-1):
            if fr[i+1][0]-fr[i-1][0]>50: continue
            # second difference ~ noise
            sd=fr[i+1][1]-2*fr[i][1]+fr[i-1][1]
            tot+=1
            if abs(fr[i][1])<25: lowd.append(sd)
            else: d2.append(sd)
            if abs(fr[i][1]-fr[i-1][1])>8 and abs(fr[i+1][1]-fr[i][1])>8 and (fr[i][1]-fr[i-1][1])*(fr[i+1][1]-fr[i][1])<0: big+=1
        print(n,s,'2nd-diff sd low %.2f high %.2f  spikes(>8 RPM and back) %d of %d frames'%(statistics.pstdev(lowd),statistics.pstdev(d2),big,tot))
