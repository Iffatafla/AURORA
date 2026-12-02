import numpy as np, pickle, math
from data import split, rows
P_LOAD,P_LAMP,P_LOADV=pickle.load(open(__import__('os').path.join(__import__('os').path.dirname(__import__('os').path.abspath(__file__)),'params.pkl'),'rb'))
VREF=12.7
RN=10
class SS:
    def __init__(s,p): s.p=p; s.reset()
    def reset(s): s.init=False; s.run=0; s.flag=False; s.buf=[]; s.nu=0
    def push(s,z,u):
        p=s.p
        if not s.init:
            s.x=z; s.P=p['R']; s.init=True; s.flag=False; return
        u=np.atleast_1d(u); xp=p['A']*s.x+float(np.dot(p['B'],u))+p['C']; Pp=p['A']**2*s.P+p['Q']
        S=Pp+p['R']; nu=z-xp; nis=nu*nu/S; K=Pp/S; s.x=xp+K*nu; s.P=(1-K)*Pp; s.nu=nu
        s.run=s.run+1 if nis>p['thr'] else 0
        s.buf.append(min(nis,10.828)); s.buf=s.buf[-p['W']:]
        m=np.mean(s.buf) if len(s.buf)==p['W'] else None
        s.flag= s.run>=p['consec'] or (m is not None and (m>p['whi'] or m<p['wlo']))
class Flat:
    def __init__(s,n): s.n=n; s.reset()
    def reset(s): s.run=0; s.flag=False; s.last=None
    def update(s,v):
        if v!=v: return
        s.run = s.run+1 if s.last is not None and v==s.last else 0
        s.last=v; s.flag = s.run>=s.n-1
def sim(runs, kP, cP, kL, dmin, dcap=40.0, nP=(0.6,2.0), nL=0.3, flatN=(30,60), gate=0.0, vmodel=False, kV=0.0):
    out=[]
    for r in runs:
        n=len(r['t']); lo=np.zeros(n,bool); la=np.zeros(n,bool); src=[]
        sl,sm=SS(P_LOADV if vmodel else P_LOAD),SS(P_LAMP); fl,fm=Flat(flatN[0]),Flat(flatN[1]); rc=lc=0; settle=0; prev=None
        for k in range(n):
            d=r['duty'][k]; P=r['P_main'][k]; L=r['lux_lamp'][k]; I=r['I_main'][k]
            if prev is not None and d!=prev: settle=2
            elif settle>0: settle-=1
            prev=d
            if d>=5:
                fl.update(I); V=r['V_main'][k]; sl.push(P,[d/100, d/100*(V-VREF)] if vmodel else d/100); fm.update(L); sm.push(L,d/100)
            else: sl.reset(); sm.reset(); fl.reset(); fm.reset()
            if d<5: rc=lc=0; L1=L2=False
            elif settle==0:
                dr=min(d,dcap); eP=cP+kP*dr+kV*dr*(r['V_main'][k]-VREF); eL=kL*dr
                rc = rc+1 if dr>=dmin and (P<nP[0]*eP or P>nP[1]*eP) else 0
                lc = lc+1 if dr>=dmin and L<nL*eL else 0
                kl=sl.flag and abs(sl.nu)>gate*eP; km=sm.flag and sm.nu<-gate*eL
                L1 = kl or fl.flag or rc>=RN
                L2 = km or fm.flag or lc>=RN
                src.append((kl,fl.flag,rc>=RN,km,fm.flag,lc>=RN))
            lo[k]=L1 if d>=5 else False; la[k]=L2 if d>=5 else False
        s=np.array(src) if src else np.zeros((0,6))
        out.append((lo,la,s.sum(0)))
    return out
def events(gt):
    ev=[];k=0
    while k<len(gt):
        if gt[k]:
            j=k
            while j<len(gt) and gt[j]: j+=1
            ev.append((k,j)); k=j
        else: k+=1
    return ev
def score(name, runs, res, gtf, which):
    tp=fp=fn=0; det=[]; lat=[]
    for r,(lo,la,_) in zip(runs,res):
        a=lo if which=='load' else la
        gt=gtf(r)
        # GT diperlebar 12 s di akhir (alarm yang masih menyala sesaat setelah fault dicabut tidak dihitung FP)
        gtx=gt.copy()
        for s,e in events(gt): gtx[s:e+12]=True
        tp+=int((a&gt).sum()); fp+=int((a&~gtx).sum()); fn+=int((~a&gt).sum())
        for s,e in events(gt):
            if e-s<5: continue
            hit=np.where(a[s:e+12])[0]
            det.append(len(hit)>0); 
            if len(hit): lat.append(int(hit[0]))
    pr=tp/max(tp+fp,1); rc=tp/max(tp+fn,1); f1=2*pr*rc/max(pr+rc,1e-9)
    print(f"  {name} [{which}] per-detik P={pr:.3f} R={rc:.3f} F1={f1:.3f} (TP {tp} FP {fp} FN {fn}) | kejadian {sum(det)}/{len(det)} terdeteksi, latensi s={lat}")
if __name__=='__main__':
    import sys
    tr,va,te=split(); F1=rows('F1'); F2=rows('F2')
    base=(0.515,1.9,10.3,10)
    cfgs={'A: tanpa gerbang':dict(),
          'B: flatN 60/300':dict(flatN=(60,300)),
          'C: B + gerbang 25%':dict(flatN=(60,300),gate=0.25),
          'D: C + model V':dict(flatN=(60,300),gate=0.25,vmodel=True,kV=15.4/100*100/100),
    }
    for nm,c in cfgs.items():
        print('==',nm)
        for sn,S in (('train',tr),('val',va),('test',te)):
            R=sim(S,*base,**c); print(f"  {sn}: detik LOAD={sum(int(x[0].sum()) for x in R)} LAMP={sum(int(x[1].sum()) for x in R)} sumber={sum(x[2] for x in R)}")
        R1=sim(F1,*base,**c); R2=sim(F2,*base,**c)
        gt1=lambda r:(r['duty']>=5)&(r['lux_lamp']<50); gt2=lambda r:(r['duty']>=5)&(r['P_main']<3)
        score('F1',F1,R1,gt1,'lamp'); score('F1',F1,R1,lambda r:np.zeros(len(r['t']),bool),'load')
        score('F2',F2,R2,gt2,'load'); score('F2',F2,R2,gt2,'lamp')
        print('   sumber F1',sum(x[2] for x in R1),' F2',sum(x[2] for x in R2))
