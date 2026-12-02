# Skor sesi fault ONLINE dari label yang ditulis firmware (kolom 'label').
# Ground truth fisik (kolom gt di log kosong): F1 = duty>=5 & lux_lamp<50 ; F2 = duty>=5 & P_main<3 W.
# Alarm s/d 12 s setelah fault berakhir tidak dihitung FP.
import sys, os; sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import numpy as np
from seg import load
from sim import events
U = r'D:\School\Uni\Semester 7\Capstone 2\SIAP LOGGING\LAST' + os.sep
S = [('F1 29Nov (persistence 10 s)', U+'sesiF1_29Nov.txt', 'LAMP_FAULT', lambda d,L,P: (d>=5)&(L<50)),
     ('F1 30Nov (persistence 3 s)',  U+'sesiF1_30Nov.txt', 'LAMP_FAULT', lambda d,L,P: (d>=5)&(L<50)),
     ('F2 29Nov (persistence 10 s)', U+'sesiF2_29Nov.txt', 'LOAD_FAULT', lambda d,L,P: (d>=5)&(P<3)),
     ('F2 30Nov (persistence 3 s)',  U+'sesiF2_30Nov.txt', 'LOAD_FAULT', lambda d,L,P: (d>=5)&(P<3))]
for nm, f, code, g in S:
    D = [r[2] for r in load(f) if r[0]=='d']
    fl = lambda c: np.array([float(d[c]) if d[c] not in ('NA','') else np.nan for d in D])
    duty, L, P = fl('duty'), fl('lux_lamp'), fl('P_main')
    a = np.array([code in d['label'] for d in D]); gt = g(duty, L, P)
    gtx = gt.copy()
    for s, e in events(gt): gtx[s:e+12] = True
    tp = int((a&gt).sum()); fp = int((a&~gtx).sum()); fn = int((~a&gt).sum())
    pr = tp/max(tp+fp,1); rc = tp/max(tp+fn,1); f1 = 2*pr*rc/max(pr+rc,1e-9)
    ev = [(s,e) for s,e in events(gt) if e-s>=5]; lat = []; det = 0
    for s, e in ev:
        h = np.where(a[s:e+12])[0]
        if len(h): det += 1; lat.append(int(h[0]))
    print(f"{nm}: P={pr:.3f} R={rc:.3f} F1={f1:.3f} (TP {tp} FP {fp} FN {fn}) | {det}/{len(ev)} kejadian, latensi {lat}")
