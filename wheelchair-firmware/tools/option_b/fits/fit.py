from load import *
def solve(A,b):
    n=len(b); M=[A[i][:]+[b[i]] for i in range(n)]
    for c in range(n):
        p=max(range(c,n),key=lambda r:abs(M[r][c])); M[c],M[p]=M[p],M[c]
        for r in range(n):
            if r!=c:
                f=M[r][c]/M[c][c]
                for k in range(c,n+1): M[r][k]-=f*M[c][k]
    return [M[i][n]/M[i][i] for i in range(n)]
def lsq(X,y):
    n=len(X[0]); A=[[sum(x[i]*x[j] for x in X) for j in range(n)] for i in range(n)]
    b=[sum(x[i]*yy for x,yy in zip(X,y)) for i in range(n)]
    w=solve(A,b); res=[yy-sum(wi*xi for wi,xi in zip(w,x)) for x,yy in zip(X,y)]
    import statistics
    return w, statistics.pstdev(res), statistics.pstdev(y)
sgn=lambda v:1 if v>0 else -1
def samples(files, straight=True, H=2, vmin=8):
    X=[];y=[]
    for n in files:
        R=[r for r in load(n) if r['mode']=='LEAN']
        for i in range(H,len(R)-H):
            dt=(R[i+H]['time_ms']-R[i-H]['time_ms'])/1000
            if dt<=0 or dt>0.12: continue
            vL,vR=R[i]['rpmL'],R[i]['rpmR']
            if straight and abs(vL-vR)>6: continue
            if min(abs(vL),abs(vR))<vmin or vL*vR<0: continue
            aL=(R[i+H]['rpmL']-R[i-H]['rpmL'])/dt; aR=(R[i+H]['rpmR']-R[i-H]['rpmR'])/dt
            IL=sum(R[j]['motorL'] for j in range(i-H,i+1))/(H+1)*sgn(vL)  # torque-signed, current leads
            IR=sum(R[j]['motorR'] for j in range(i-H,i+1))/(H+1)*sgn(vR)
            v=(vL+vR)/2
            X.append([IL,IR,sgn(v),v]); y.append((aL+aR)/2)
    return X,y
if __name__ == "__main__":
    import sys
    files=sys.argv[1:] or ["LEAN0018","LEAN0019","LEAN0022","LEAN0024"]
    X,y=samples(files)
    w,r,s=lsq(X,y); print('straight n=%d  a[RPM/s]= %.2f*IL + %.2f*IR + %.1f*sgn + %.3f*v   resid %.1f of %.1f'%(len(y),*w,r,s))
    X2=[[x[0]+x[1],x[2],x[3]] for x in X]
    w,r,s=lsq(X2,y); print('sum:  a= %.2f*(IL+IR) + %.1f*sgn + %.3f*v  resid %.1f of %.1f'%(len(y),*w,r,s) if False else ('sum: k=%.3f RPM/s/A (sum), c=%.1f, b=%.3f resid %.1f/%.1f'%(*w,r,s)))
