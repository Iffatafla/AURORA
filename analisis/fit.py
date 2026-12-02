import numpy as np, math
import kfi
from data import split, rows
def segs_of(runs, zfun, ufun, act, minlen=10):
    out=[]
    for r in runs:
        a=act(r); z=zfun(r); U=ufun(r)
        ok=a & ~np.isnan(z) & ~np.isnan(U).any(axis=1)
        k=0;n=len(z)
        while k<n:
            if not ok[k]: k+=1; continue
            j=k
            while j<n and ok[j]: j+=1
            if j-k>=minlen: out.append((z[k:j],U[k:j]))
            k=j
    return out
def fit(name, tr, va, te, zf, uf, act, consec=10, W=10, thr_mult=1.5):
    S=[segs_of(x,zf,uf,act) for x in (tr,va,te)]
    A,B,c,var,cond=kfi.identify(S[0])
    scale=float(np.var(np.concatenate([z for z,_ in S[0]])))
    Q,R,edge=kfi.fit_QR_ml(S[0],A,B,c,scale)
    (nu,Sv,nis_tr),L_tr=kfi.run_kf_segs(S[0],A,B,c,Q,R)
    (_,_,nis_va),L_va=kfi.run_kf_segs(S[1],A,B,c,Q,R)
    (_,_,nis_te),L_te=kfi.run_kf_segs(S[2],A,B,c,Q,R)
    emp=float(np.percentile(nis_va,99.9)); thr=thr_mult*max(emp,6.635)
    mv=np.concatenate([kfi.window_mean(n,W) for n in L_tr+L_va]); mv=mv[~np.isnan(mv)]
    whi=max(kfi.chi2_quantile(0.999,W)/W,1.2*mv.max()); wlo=min(kfi.chi2_quantile(0.001,W)/W,0.8*mv.min())
    fa=lambda L: sum(int(kfi.detect_all(n,thr,consec,W,whi,wlo).sum()) for n in L)
    tau=-1/math.log(A) if 0<A<1 else None
    print(f"[{name}] A={A:.5f} B={B} C={c:.4f} Q={Q:.4g} R={R:.4g} edgeQR={edge} tau={tau}")
    print(f"   n train/val/test={len(nis_tr)}/{len(nis_va)}/{len(nis_te)}  meanNIS tr={nis_tr.mean():.2f} va={nis_va.mean():.2f} te={nis_te.mean():.2f}")
    print(f"   p99.9 val={emp:.2f} -> thr={thr:.2f}; whi={whi:.2f} wlo={wlo:.4f}; detik alarm tr/va/te={fa(L_tr)}/{fa(L_va)}/{fa(L_te)}")
    return dict(A=A,B=B,C=c,Q=Q,R=R,thr=thr,consec=consec,W=W,whi=whi,wlo=wlo,tau=tau)
if __name__=='__main__':
    tr,va,te=split()
    act=lambda r: r['duty']>=5
    P1=fit('load', tr,va,te, lambda r:r['P_main'], lambda r:(r['duty']/100)[:,None], act)
    P2=fit('lamp_light', tr,va,te, lambda r:r['lux_lamp'], lambda r:(r['duty']/100)[:,None], act)
    P3=fit('load(+V)', tr,va,te, lambda r:r['P_main'], lambda r:np.column_stack([r['duty']/100, r['duty']/100*(r['V_main']-12.7)]), act)
    import pickle; pickle.dump((P1,P2,P3),open('params.pkl','wb'))
