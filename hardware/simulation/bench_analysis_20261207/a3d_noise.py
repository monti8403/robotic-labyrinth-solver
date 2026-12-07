from common import *
from recon import *
from scipy.signal import savgol_filter
import sys
nm=sys.argv[1]; path,P=(R1,P1) if nm=="R1" else (R2,P2)
d=load(path); n=len(d['t_s']); i0,i1=pwm_window(d); o=recon(d,P,reset_rows=(pwm_window(d)[0],))
upd=o['updated'].copy(); upd[:i0]=False; upd[i1+1:]=False
# segmenti contigui aggiornati
def segs(mask,minlen):
    out=[];s=None
    for k in range(len(mask)+1):
        on=k<len(mask) and mask[k]
        if on and s is None: s=k
        if (not on) and s is not None:
            if k-s>=minlen: out.append((s,k-1))
            s=None
    return out
S=segs(upd,9)
for ax,pre,pt,dt_,v in (("roll","roll_pre","pterm_y","dterm_y","vy_mm_s"),("pitch","pitch_pre","pterm_x","dterm_x","vx_mm_s")):
    res={"all":[],"slow<10":[],"mid10-50":[],"fast>50":[]}; resd={k:[] for k in res}; resp={k:[] for k in res}
    for a,b in S:
        for key,store in ((pre,res),(dt_,resd),(pt,resp)):
            x=o[key][a:b+1]; sm=savgol_filter(x,7,2); r=x-sm
            sp=np.abs(d[v][a:b+1])
            for k,rr,s_ in zip(range(len(r)),r,sp):
                store["all"].append(rr)
                store["slow<10" if s_<10 else ("mid10-50" if s_<50 else "fast>50")].append(rr)
    print(f"{nm} {ax}: residuo dal liscio SG(7,2) del comando pre-comp:")
    for k in res:
        r=np.array(res[k]); rd=np.array(resd[k]); rp=np.array(resp[k])
        if len(r)>10: print(f"   {k:9s} n={len(r):4d} std tot={r.std():.3f} (p95|r|={np.percentile(np.abs(r),95):.3f}, p99={np.percentile(np.abs(r),99):.3f}) | da kd*v std={rd.std():.3f} | da kp*e std={rp.std():.3f}")
