import numpy as np, math, kfi
from data import split, rows
def bsegs(runs, skipdi=1.0, skipn=4):
    """meniru firmware: segmen di mana filter baterai jalan (reset saat sweep/lompatan)"""
    out=[]
    for r in runs:
        V=r['V_bat'];I=r['I_bat'];pvV=r['V_pv'];pvA=r['I_pv'];Vm=r['V_main']
        prev=np.nan;skip=0;cz=[];cu=[]
        def flush():
            if len(cz)>=10: out.append((np.array(cz),np.array(cu)))
            cz.clear();cu.clear()
        for k in range(len(V)):
            act=not np.isnan(V[k]) and Vm[k]>5
            dI=0.0 if np.isnan(prev) else I[k]-prev
            if not np.isnan(I[k]): prev=I[k]
            sw=(pvV[k]>=18 and pvA[k]<0.3) or abs(dI)>skipdi
            if sw: skip=skipn
            if not act: flush(); prev=np.nan; continue
            if skip>0: skip-=1; flush(); continue
            cz.append(V[k]); cu.append([I[k],dI])
        flush()
    return out
def fitA1(S):
    # V_k - V_{k-1} = B1 I + B2 dI  (A=1, C=0)
    y=np.concatenate([z[1:]-z[:-1] for z,U in S]); X=np.vstack([U[1:] for z,U in S])
    B,*_=np.linalg.lstsq(X,y,rcond=None); return B
if __name__=='__main__':
    tr,va,te=split()
    for skn,sdi in ((4,1.0),(4,0.3),(6,0.3),(8,0.3),(10,0.3)):
        S=[bsegs(x,sdi,skn) for x in (tr,va,te)]
        B=fitA1(S[0]); scale=np.var(np.concatenate([np.diff(z) for z,_ in S[0]]))
        Q,R,e=kfi.fit_QR_ml(S[0],1.0,B,0.0,scale)
        Ls=[kfi.run_kf_segs(s,1.0,B,0.0,Q,R)[1] for s in S]
        emp=max(np.percentile(np.concatenate(Ls[1]),99.9),6.635)
        # aturan lama: thr = maks(6.635, 1.5 x maks min-5 NIS val)
        mm=max(max(np.convolve(n,np.ones(5),'valid')*0 + np.array([n[i:i+5].min() for i in range(len(n)-4)])) if len(n)>5 else 0 for n in Ls[1])
        thr=max(6.635,1.5*mm)
        mv=np.concatenate([kfi.window_mean(n,10) for n in Ls[1]]); whi=min(1.5*np.nanmax(mv),10.0)
        fa=[sum(int(kfi.detect_all(n,thr,5,10,whi,-1).sum()) for n in L) for L in Ls]
        on=[sum(len(z) for z,_ in s) for s in S]
        print(f"skip dI>{sdi} N={skn}: B={B} Q={Q:.3g} R={R:.3g} thr={thr:.2f} whi={whi:.2f} filter-aktif={on} alarm tr/va/te={fa}")
    # model lama pada data baru
    B=np.array([-7.070561e-05,-0.095417936]);Q=8.2046961e-07;R=2.9961427e-06
    S=[bsegs(x) for x in (tr,va,te)]
    Ls=[kfi.run_kf_segs(s,1.0,B,0.0,Q,R)[1] for s in S]
    print('LAMA:',[sum(int(kfi.detect_all(n,10.4113,5,10,10.0,-1).sum()) for n in L) for L in Ls])
