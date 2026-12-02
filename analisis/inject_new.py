# Injeksi gangguan sintetis pada data TEST (sesiE 27/28 Nov) dengan parameter v3 + logika firmware akhir
# (gerbang 25 %, persistence 3 s, flatline lampu tidak dipakai, settle 2 s).
import numpy as np, sim
from data import split
sim.P_LOADV['consec']=3; sim.P_LAMP['consec']=3; sim.RN=3
tr,va,te=split()
def segs(r,minlen=25):
    d=r['duty'];out=[];s=0
    for k in range(1,len(d)+1):
        if k==len(d) or d[k]!=d[s]:
            if d[s]>=10 and k-s>=minlen: out.append((s+4,k))   # mulai setelah settle
            s=k
    return out
FAULTS={
 'LOAD drop 20%':('P_main',lambda x,i:x*0.80,'load'),
 'LOAD drop 30%':('P_main',lambda x,i:x*0.70,'load'),
 'LOAD drop 50%':('P_main',lambda x,i:x*0.50,'load'),
 'LOAD putus (P=idle 1,9 W)':('P_main',lambda x,i:np.full_like(x,1.9),'load'),
 'LOAD naik 30%':('P_main',lambda x,i:x*1.30,'load'),
 'LOAD naik 60%':('P_main',lambda x,i:x*1.60,'load'),
 'LAMP lux turun 20%':('lux_lamp',lambda x,i:x*0.80,'lamp'),
 'LAMP lux turun 30%':('lux_lamp',lambda x,i:x*0.70,'lamp'),
 'LAMP lux turun 50%':('lux_lamp',lambda x,i:x*0.50,'lamp'),
 'LAMP sensor tertutup (lux 0)':('lux_lamp',lambda x,i:np.zeros_like(x),'lamp'),
 'LAMP drift -1%/s':('lux_lamp',lambda x,i:x*np.clip(1-0.01*i,0,1),'lamp'),
}
base=(0.5286,1.19,10.82,10.0)
kw=dict(flatN=(60,10**9),gate=0.25,vmodel=True,kV=0.1818)
print('Normal (tanpa injeksi) test:',[ (int(a.sum()),int(b.sum())) for a,b,_ in sim.sim(te,*base,**kw)])
print(f"{'gangguan':32s} kejadian  latensi(med/maks)  recall/detik  FP-lain")
for nm,(col,f,which) in FAULTS.items():
    det=n=0;lat=[];tp=tot=0;fp=0
    for r in te:
        for s,e in segs(r):
            q={k:v.copy() for k,v in r.items()}
            q[col][s:e]=f(q[col][s:e],np.arange(e-s))
            lo,la,_=sim.sim([q],*base,**kw)[0]
            a=lo if which=='load' else la; o=la if which=='load' else lo
            n+=1; h=np.where(a[s:e])[0]; tot+=e-s; tp+=int(a[s:e].sum())
            if len(h): det+=1; lat.append(int(h[0]))
            m=np.ones(len(a),bool); m[s:e+12]=False; fp+=int(a[m].sum())
    L=f"{int(np.median(lat))}/{max(lat)} s" if lat else '-'
    print(f"{nm:32s} {det:3d}/{n:<3d}   {L:>12s}       {tp/tot:5.2f}       {fp}")
