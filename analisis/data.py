import numpy as np, sys
sys.path.insert(0,__import__('os').path.dirname(__import__('os').path.abspath(__file__))); from seg import load, H
import os
U=r'D:\School\Uni\Semester 7\Capstone 2\SIAP LOGGING\LAST'+os.sep
F={'D':U+'sesiD_28Nov.txt','D2f':U+'sesiD2_28Nov (ada sesiD diawal yg terpotong karena error).txt',
   'E27':U+'sesiE_27Nov.txt','E28':U+'sesiE_28Nov (pas mode PIR keputus-putus).txt',
   'F1':U+'f1.txt','F2':U+'f2.txt'}
def rows(key, lo=0, hi=10**9):
    """baris data dari file, dengan indeks baris-file antara lo..hi; dipecah jadi 'run' kontinu (t naik 1 s)."""
    R=[r for r in load(F[key]) if r[0]=='d' and lo<=r[1]<hi]
    runs=[];cur=[]
    for _,i,d in R:
        t=float(d['t'])
        if cur and not (0.5 < t-float(cur[-1]['t']) < 1.5): runs.append(cur); cur=[]
        cur.append(d)
    if cur: runs.append(cur)
    out=[]
    for r in runs:
        def fv(v):
            try: return float(v)
            except: return np.nan
        a={c:np.array([fv(x[c]) for x in r]) for c in H if c not in('label','gt_label')}
        out.append(a)
    return out
# pembagian data (ditetapkan sebelum melihat hasil)
def split():
    tr = rows('D') + rows('D2f',0,1132)
    va = rows('D2f',1132)
    te = rows('E28',0,1084) + rows('E28',1084) + rows('E27',870,2071)
    return tr,va,te
if __name__=='__main__':
    tr,va,te=split()
    for n,s in (('train',tr),('val',va),('test',te)):
        print(n,len(s),'run',[len(r['t']) for r in s], 'lampu-on s:',sum(int((r['duty']>=5).sum()) for r in s))
    for k in ('F1','F2'):
        print(k,[len(r['t']) for r in rows(k)])
