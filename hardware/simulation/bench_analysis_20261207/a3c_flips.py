from common import *
from recon import *
import sys
nm=sys.argv[1]; path,P=(R1,P1) if nm=="R1" else (R2,P2)
d=load(path); n=len(d['t_s']); i0,i1=pwm_window(d); o=recon(d,P,reset_rows=(pwm_window(d)[0],)); t=d['t_s']
# usa recon solo in finestra: compara
dr=np.abs(o['roll_rec']-d['roll_cmd_deg'])[i0:i1+1]; dp=np.abs(o['pitch_rec']-d['pitch_cmd_deg'])[i0:i1+1]
print(f"{nm} ricostruzione nella finestra PWM: righe={i1-i0+1}; |diff|>0.011 roll {int((dr>0.011).sum())} pitch {int((dp>0.011).sum())}; max diff roll {dr.max():.3f} pitch {dp.max():.3f}")
bad=np.where((dr>0.011)|(dp>0.011))[0]+i0
print("  righe discordanti:",bad[:20].tolist())
# cambi di direzione del compensatore (ricostruiti) nella finestra, escluse le righe di reset (dir -> 0)
for ax,key,cm in (("roll","dirr","roll_cmd_deg"),("pitch","dirp","pitch_cmd_deg")):
    dr_=o[key][i0:i1+1]; tt=t[i0:i1+1]
    flips=[(i0+k,tt[k],dr_[k-1],dr_[k]) for k in range(1,len(dr_)) if dr_[k]!=dr_[k-1] and dr_[k]!=0 and dr_[k-1]!=0]
    firsts=[(i0+k,tt[k]) for k in range(1,len(dr_)) if dr_[k]!=0 and dr_[k-1]==0]
    resets=[(i0+k,tt[k]) for k in range(1,len(dr_)) if dr_[k]==0 and dr_[k-1]!=0]
    print(f" {ax}: flip +-1 (ricostruiti): {len(flips)} ; attivazioni da 0: {len(firsts)} ; reset a 0: {len(resets)}")
    print("   tempi flip (s):",[round(x[1],2) for x in flips][:60])
    cmd=d[cm]; jp=np.abs(np.diff(cmd[i0:i1+1]))
    ok=(d['failsafe'][i0+1:i1+1]==0)&(d['failsafe'][i0:i1]==0)
    j1=(jp>1.0)&ok; print(f"   salti log |delta|>1 deg tra righe consecutive (escl. failsafe): {int(j1.sum())} ; >0.5: {int(((jp>0.5)&ok).sum())}; incl. failsafe: {int((jp>1.0).sum())}")
    # ampiezza salti flip: log
    fj=[abs(cmd[k]-cmd[k-1]) for k,_,_,_ in flips]
    if fj: print(f"   ampiezza del salto del comando ai flip: med={np.median(fj):.2f} min={min(fj):.2f} max={max(fj):.2f}")
    # intervallo tra flip
    ts=np.array([x[1] for x in flips])
    if len(ts)>2: print(f"   intervallo tra flip: med={np.median(np.diff(ts)):.2f}s  min={np.min(np.diff(ts)):.2f}s")
# rumore pre-comp (alta frequenza) in moto: Delta(pre)/sqrt2
for ax,key,v in (("roll","roll_pre","vy_mm_s"),("pitch","pitch_pre","vx_mm_s")):
    x=o[key][i0:i1+1]; ok=o['updated'][i0:i1+1]
    dx=np.diff(x); okd=ok[1:]&ok[:-1]
    sp=np.abs(d[v][i0+1:i1+1])
    print(f" {ax} pre-comp incrementi frame-frame (|d|): ", end="")
    for lbl,m in (("ferma |v|<3",sp<3),("moto 3-50",(sp>=3)&(sp<50)),("veloce >50",sp>=50)):
        mm=okd&m
        if mm.sum()>5: print(f"[{lbl}: n={int(mm.sum())} std={dx[mm].std():.3f} p95|d|={np.percentile(np.abs(dx[mm]),95):.3f} p99={np.percentile(np.abs(dx[mm]),99):.3f}]",end=" ")
    print()
