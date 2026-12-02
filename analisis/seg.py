import sys
H='t,duty,V_main,I_main,P_main,V_pv,I_pv,P_pv,V_bat,I_bat,I_bat_sq,NTC3,T_LM75,lux_amb,lux_lamp,PIR,fault,label,fault_mask,kf_Vbat,kf_Pmain,kf_Vpv,nis_batV,nis_mainP,nis_pvV,nis_temp,gt_fault,gt_label,lora_tx,soc,pir_cnt,bat_lvl'.split(',')
def load(p):
    rows=[]
    for i,ln in enumerate(open(p,encoding='utf-8',errors='replace')):
        ln=ln.strip()
        if ln.startswith('#'): rows.append(('#',i,ln)); continue
        f=ln.split(',')
        if len(f)!=len(H) : continue
        try: float(f[0]); float(f[1])
        except: continue
        rows.append(('d',i,dict(zip(H,f))))
    return rows
if __name__=='__main__':
    for p in sys.argv[1:]:
        R=load(p); D=[r[2] for r in R if r[0]=='d']
        print('==',p.split('/')[-1],len(D))
        s=0
        for i in range(1,len(D)+1):
            if i==len(D) or D[i]['duty']!=D[s]['duty'] or float(D[i]['t'])<float(D[i-1]['t']):
                if i-s>=5: print(f"  t={float(D[s]['t']):7.0f} dur={i-s:4d} duty={D[s]['duty']:>5} P={D[i-1]['P_main']:>7} lux={D[i-1]['lux_lamp']:>6} NTC={D[s]['NTC3']}->{D[i-1]['NTC3']} V={D[i-1]['V_main']}")
                s=i
