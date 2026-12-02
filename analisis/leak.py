import sys; sys.path.insert(0,'/home/claude/fit'); sys.path.insert(0,'/tmp')
import numpy as np
from data import split, rows
from sim import SS
p=dict(A=0.076084579,B=np.array([-0.0084803576]),C=0.22526953,Q=7.5343331e-05,R=3.6689755e-05,thr=71.365979,consec=5,W=10,whi=9.2478849,wlo=0.00083254548)
def run(runs, add=0.0):
    tot=0; alarm=0; mx=0; lats=[]
    for r in runs:
        s=SS(p); n=len(r['t']); first=None; started=False
        for k in range(n):
            d=r['duty'][k]; V=r['V_main'][k]; I=r['I_main'][k]
            if d<1 and V>5 and I==I:
                s.push(I+add,[V]); tot+=1
                if (s.flag and s.nu>0) or I+add>0.30:
                    alarm+=1
                    if first is None: first=tot
            else: s.reset()
    return tot,alarm
tr,va,te=split()
I0=np.concatenate([r['I_main'][r['duty']<1] for r in tr+va+te]); print('I_main duty0: n=%d min/med/max %.3f/%.3f/%.3f'%(len(I0),np.nanmin(I0),np.nanmedian(I0),np.nanmax(I0)))
for nm,S in (('train',tr),('val',va),('test',te),('F1',rows('F1')),('F2',rows('F2'))):
    print(nm,'detik duty0 / alarm (normal):',run(S))
print('--- injeksi sintetis arus bocor ke I_main saat duty 0 (test+val+train):')
for add in (0.05,0.10,0.15,0.20,0.30,0.48):
    t=a=0
    for S in (tr,va,te):
        x,y=run(S,add); t+=x; a+=y
    print('  +%.2f A : alarm %d / %d detik duty0 (%.0f%%)'%(add,a,t,100*a/max(t,1)))
