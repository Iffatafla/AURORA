# Injeksi gangguan sintetis pada V_bat dengan model baterai v2.1 (parameter firmware akhir).
# Data: segmen aktif filter baterai (bsegs, skip |dI|>0,3 A, 4 sampel) dari train/val/test, V_bat >= 12,2 V (domain model).
import numpy as np, kfi
from bat import bsegs
from data import split
B=np.array([-0.00015329,-0.11402207]);Q=6.07e-07;R=2.35e-07
THR,CONSEC,W,WHI=13.07,5,10,7.67
tr,va,te=split()
SEG=[s for x in (tr,va,te) for s in bsegs(x,0.3,4)]
def run(z,U):
    nis=kfi.run_kf_segs([(z,U)],1.0,B,0.0,Q,R)[1][0]
    return kfi.detect_all(nis,THR,CONSEC,W,WHI,-1)
print('Normal (tanpa injeksi):',sum(int(run(z,U).sum()) for z,U in SEG),'detik alarm dari',sum(len(z) for z,_ in SEG),'detik filter aktif')
DUR=60
def events(z):
    out=[]; k=40
    while k+DUR+12<=len(z) and z[k:k+DUR].min()>=12.2: out.append(k); k+=DUR+80
    return out
FAULT={}
for d in (-0.05,-0.10,-0.20,+0.10,+0.20):
    FAULT[f'lompatan menetap {d:+.2f} V ({DUR} s)']=(lambda z,k,d=d:(z.__setitem__(slice(k,k+DUR),z[k:k+DUR]+d)))
for r in (-0.002,-0.005):
    FAULT[f'drift {r*1000:+.0f} mV/s ({DUR} s)']=(lambda z,k,r=r:(z.__setitem__(slice(k,k+DUR),z[k:k+DUR]+r*np.arange(1,DUR+1))))
FAULT['derau +20 mV rms (60 s)']=(lambda z,k:(z.__setitem__(slice(k,k+DUR),z[k:k+DUR]+np.random.default_rng(1).normal(0,0.02,DUR))))
print(f"{'gangguan':36s} kejadian  latensi(med/maks)  FP-lain")
for nm,f in FAULT.items():
    n=det=fp=0;lat=[]
    for z,U in SEG:
        for k in events(z):
            zz=z.copy(); f(zz,k); a=run(zz,U); n+=1
            h=np.where(a[k:k+DUR])[0]
            if len(h): det+=1; lat.append(int(h[0]))
            m=np.ones(len(a),bool); m[k:k+DUR+12]=False; fp+=int(a[m].sum())
    L=f"{int(np.median(lat))}/{max(lat)} s" if lat else '-'
    print(f"{nm:36s} {det:3d}/{n:<3d}   {L:>12s}      {fp}")
