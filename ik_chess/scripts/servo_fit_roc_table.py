"""#189 follow-up: the model-relative guard ROC table from servo_fit_roc.py output. python servo_fit_roc_table.py roc_series.npz DS.npz  (onset of the e8g8 runaway taken as 262.4 s into the game run, from the log)"""
import sys
import numpy as np, json
S=np.load(sys.argv[1]); keys=sorted({k.rsplit('|',1)[0] for k in S.files})
D=np.load(sys.argv[2]); t0_game=D['20261121_184503/t'][0]
def roll_min(t,r,W):
    if W==0: return r
    out=np.full(len(r),-np.inf)
    for i in range(len(r)):
        j=np.searchsorted(t,t[i]-W)
        if t[i]-t[0]>=W: out[i]=np.nanmin(r[j:i+1])
    return out
clean={};fault={}
for k in keys:
    run,name=k.split('|'); t=S[k+'|t']; r=S[k+'|hm']-S[k+'|hp']
    if run.endswith('130855'): fault[k]=(t,r,S[k+'|hm']); continue
    if run.endswith('184503') and name=='move e8g8':
        on=t0_game+262.4; fault[k]=(t,r,S[k+'|hm']); on_abs=on
        sel=t<on; clean[k+'(before 262.4 s)']=(t[sel],r[sel]); continue
    clean[k]=(t,r)
print('clean plans',len(clean),'ticks',sum(len(v[0]) for v in clean.values()),'| worst measured-minus-predicted over clean ticks: %.1f mm'%max(np.nanmax(v[1]) for v in clean.values()))
worst=sorted(((np.nanmax(v[1]),k) for k,v in clean.items()),reverse=True)[:5]; print('top residual plans',[(round(a,1),k) for a,k in worst])
print('m  | false-trip plans /%d (tick / 0.25s / 0.5s) | stall 13:08 detect time after onset (tick/0.25s) | e8g8 detect: s before the 17 deg tracking abort (tick/0.25s/0.5s)'%len(clean))
fk=[k for k in fault]; ks=[k for k in fault if k.startswith('20261121_130855')][0]; ke=[k for k in fault if 'e8g8' in k][0]
t_ab=t0_game+263.97   # last logged tick = abort
for m in list(range(2,16)):
    fa=[]
    for W in (0,0.25,0.5):
        n=0
        for k,(t,r) in clean.items():
            rm=roll_min(t,r,W)
            if np.nanmax(rm)>m: n+=1
        fa.append(n)
    det=[]
    t,r,hm=fault[ks]
    for W in (0,0.25):
        rm=roll_min(t,r,W); i=np.flatnonzero(rm>m); det.append('%.2f s'%(t[i[0]]-t[0]) if len(i) else 'miss')
    t,r,hm=fault[ke]; det2=[]
    for W in (0,0.25,0.5):
        rm=roll_min(t,r,W); rm=np.where(t>=t0_game+262.4,rm,-np.inf); i=np.flatnonzero(rm>m); det2.append('%.2f s'%(t_ab-t[i[0]]) if len(i) else 'miss')
    print('%2d | %d / %d / %d | %s | %s'%(m,fa[0],fa[1],fa[2],' / '.join(det),' / '.join(det2)))
t,r,hm=fault[ke]; i=np.flatnonzero(t>=t0_game+262.4); print('e8g8 fault: peak hm %.1f resid %.1f; first lag>6 deg at', hm[i].max(), r[i].max())
lag=S[ke+'|lag_deg']; j=np.flatnonzero(lag.max(1)>6)
print('first tick joint lag>6 deg: %.2f s after onset; abort at %.2f s after onset'%(t[j[0]]-(t0_game+262.4),t_ab-(t0_game+262.4)))
j=np.flatnonzero(hm>20); print('hm>20 mm at %.2f s after onset'%(t[j[0]]-(t0_game+262.4)) if len(j) else '')
t,r,hm=fault[ks]; print('stall plan: hm max %.1f, 40mm guard first at'%hm.max(), (t[np.flatnonzero(hm>40)[0]]-t[0]) if (hm>40).any() else None,'s; plan length %.2f s'%(t[-1]-t[0]))
print('worst sustained (0.5 s) residual per clean plan, top 6:')
res=sorted(((np.nanmax(roll_min(t,r,0.5)),k) for k,(t,r) in clean.items()),reverse=True)[:6]
for a,k in res: print('  %.1f mm'%a,k)
