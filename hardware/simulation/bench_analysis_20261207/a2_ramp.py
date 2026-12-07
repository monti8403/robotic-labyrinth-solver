import csv, numpy as np
from common import *
def rd(p):
    rows=list(csv.DictReader(open(p)))
    out={}
    for ax in ("roll","pitch"):
        r=[x for x in rows if x['axis']==ax]
        o={k:np.array([float(x[k]) for x in r]) for k in r[0] if k not in("axis","dir")}
        o['dir']=np.array([x['dir'] for x in r]); out[ax]=o
    return out
U=rd(D+"stiction_ramp_20261207.csv"); C=rd(D+"stiction_ramp_compensated_20261207.csv")
prim={"roll":"dy_px","pitch":"dx_px"}   # primary image axis for each tilt axis (from data)
def analyse(o,ax,cmdk,thrs=(0.3,0.5,0.8,1.0),sentk=None):
    d=o[prim[ax]]; c=o[cmdk]; dr=o['dir']
    irev=int(np.where(dr=='down')[0][0])-1     # last 'up' idx = reversal point
    print(f"  [{ax}] reversal idx={irev} cmd(des)={c[irev]:.2f} disp={d[irev]:.2f} px; start disp {d[0]}")
    # plateau noise after reversal: use samples between irev+1 and irev+8 relative to d[irev+1..]
    pl=d[irev+1:irev+9]; print(f"    plateau post-rev (8 samples) mean={pl.mean():.2f} std={pl.std(ddof=1):.2f} range=[{pl.min():.2f},{pl.max():.2f}]")
    ref=np.median(d[irev+1:irev+6])
    for t in thrs:
        # first idx after irev+? where |d-ref|>t
        k=None
        for i in range(irev+1,len(d)):
            if abs(d[i]-ref)>t: k=i; break
        if k is None: print(f"    onset down thr={t}: none"); continue
        band_des=c[irev]-c[k]
        s=f"    onset down thr {t} px: idx={k} des={c[k]:.2f} -> band(des)={band_des:.2f} deg"
        if sentk: s+=f"; sent {o[sentk][irev]:.2f}->{o[sentk][k]:.2f} (band sent={o[sentk][irev]-o[sentk][k]:.2f})"
        print(s)
    # up-branch initial onset
    for t in (0.2,0.3,0.5):
        k=next((i for i in range(1,irev+1) if abs(d[i]-d[0])>t),None)
        print(f"    onset up (from start) thr {t}: idx={k} des={c[k] if k is not None else None}")
    return irev
print("=== UNCOMPENSATED (cmd_deg)")
for ax in ("roll","pitch"): analyse(U[ax],ax,"cmd_deg")
print("=== COMPENSATED (des_deg, sent_deg)")
for ax in ("roll","pitch"): analyse(C[ax],ax,"des_deg",sentk="sent_deg")

print("\n=== SLOPES px/deg (regression of primary displacement vs commanded/sent angle on engaged windows) and STICK-SLIP")
def reg(x,y):
    A=np.vstack([x,np.ones_like(x)]).T; m,q=np.linalg.lstsq(A,y,rcond=None)[0]; return m,q
# windows [i0,i1] inclusive  (engaged = from onset to saturation/end of branch)
W={ "U":{"roll":{"up":(19,35),"down":(68,70)}, "pitch":{"up":(20,35),"down":(65,70)}},
    "C":{"roll":{"up":(5,35),"down":(48,70)},   "pitch":{"up":(18,35),"down":(43,70)}} }
slopes={}
for tag,S in (("U",U),("C",C)):
    for ax in ("roll","pitch"):
        o=S[ax]; d=o[prim[ax]]; ck="cmd_deg" if tag=="U" else "sent_deg"; c=o[ck]
        for br,(i0,i1) in W[tag][ax].items():
            m,q=reg(c[i0:i1+1],d[i0:i1+1])
            span=c[i1]-c[i0]
            slopes[(tag,ax,br)]=m
            print(f" {tag} {ax:5s} {br:4s} idx {i0}-{i1}: slope={m:+.2f} px/deg ; endpoint slope={(d[i1]-d[i0])/(c[i1]-c[i0]):+.2f}; cmd span {c[i0]:.1f}->{c[i1]:.1f}; disp {d[i0]:.2f}->{d[i1]:.2f}")
# scale used: |mean of long-window slopes|
SC={"roll":None,"pitch":None}
for ax in("roll","pitch"):
    v=[abs(slopes[("C",ax,"up")]),abs(slopes[("C",ax,"down")])]
    SC[ax]=float(np.mean(v)); print(" scale",ax,"=",round(SC[ax],2),"px/deg  (C up/down:",[round(x,2) for x in v],")  uncomp up:",round(abs(slopes[("U",ax,"up")]),2))
print("\n-- stick-slip jumps (step_jump_px > thr within engaged windows)")
def ss(tag,S,thr=0.25):
    for ax in ("roll","pitch"):
        o=S[ax]; j=o['step_jump_px']
        for br,(i0,i1) in W[tag][ax].items():
            jj=j[i0+1:i1+1]   # jumps arriving in window (exclude onset sample's own? keep)
            big=jj[jj>thr]
            if len(big)==0: print(f" {tag} {ax} {br}: none"); continue
            deg=big/SC[ax]
            # gaps between big jumps in steps(=0.1deg)
            idx=np.where(jj>thr)[0]; gaps=np.diff(idx)*0.1
            print(f" {tag} {ax:5s} {br:4s}: n={len(big)}/{len(jj)} steps  px: med={np.median(big):.2f} mean={big.mean():.2f} p90={np.percentile(big,90):.2f} max={big.max():.2f} | deg(scale {SC[ax]:.2f}): med={np.median(deg):.2f} mean={deg.mean():.2f} max={deg.max():.2f} | spacing between jumps(deg cmd): med={np.median(gaps) if len(gaps) else float('nan'):.2f} mean={gaps.mean() if len(gaps) else float('nan'):.2f}")
ss("U",U); ss("C",C)
print("\n-- sensitivity of deg conversion: scale from uncomp up-branch endpoints")
for ax in("roll","pitch"): print(ax, "uncomp-up slope", abs(slopes[("U",ax,"up")]))
