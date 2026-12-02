from data import split, rows
import numpy as np
tr,va,te=split()
def steady(S):
    X=[];y=[];L=[];D=[]
    for r in S:
        d=r['duty']
        if len(d)<5: continue
        st=np.r_[False,False,False,(d[3:]==d[2:-1])&(d[2:-1]==d[1:-2])&(d[1:-2]==d[:-3])]&(d>=5)
        m=st&~np.isnan(r['P_main'])
        X.append(np.column_stack([np.ones(m.sum()),d[m],d[m]*(r['V_main'][m]-12.7)])); y.append(r['P_main'][m]); L.append(r['lux_lamp'][m]); D.append(d[m])
    return np.vstack(X),np.concatenate(y),np.concatenate(L),np.concatenate(D)
X,y,L,D=steady(tr)
th,*_=np.linalg.lstsq(X,y,rcond=None); print('P = %.3f + %.4f d + %.4f d(V-12.7)'%tuple(th))
kl=np.sum(L*D)/np.sum(D*D); print('lux = %.3f d (tanpa intersep)'%kl)
for nm,S in (('val',va),('test',te),('F1',rows('F1')),('F2',rows('F2'))):
    X2,y2,L2,D2=steady(S); r=y2/(X2@th); rl=L2/(kl*D2)
    print(nm,'rasio P obs/eksp p1/med/max %.2f/%.2f/%.2f  lux p1/med/max %.2f/%.2f/%.2f'%(np.percentile(r,1),np.median(r),r.max(),np.percentile(rl,1),np.median(rl),rl.max()))
print('cek V rendah 11.46 V duty 40: eksp %.1f obs 13.3'%(th@[1,40,40*(11.46-12.7)]))
for nm,S in (('tr',tr),('va',va),('te',te)):
    b=0
    for r in S:
        x=r['I_bat'];run=0
        for k in range(1,len(x)):
            run=run+1 if x[k]==x[k-1] else 0; b=max(b,run+1)
    print(nm,'run konstan I_bat terpanjang',b)
