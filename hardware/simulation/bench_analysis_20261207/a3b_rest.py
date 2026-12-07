from common import *
from recon import *
d=load(R1); n=len(d['t_s']); i0,i1=pwm_window(d); o=recon(d,P1,reset_rows=(pwm_window(d)[0],)); t=d['t_s']
f=(d['ball_found']==1)
W=21
rest=np.zeros(n,bool)
for k in range(W//2,n-W//2):
    a=slice(k-W//2,k+W//2+1)
    if f[a].all():
        rx=np.ptp(d['x_raw_mm'][a]); ry=np.ptp(d['y_raw_mm'][a])
        rest[k]= rx<1.0 and ry<1.0
segs=[];s=None
for k in range(n+1):
    on=k<n and rest[k]
    if on and s is None: s=k
    if (not on) and s is not None:
        if k-s>=30:
            if s<=i1<k-1:
                segs.append((s,i1)); 
                if k-1-(i1+1)>=30: segs.append((i1+1,k-1))
            else: segs.append((s,k-1))
        s=None
tgt=(104.0,98.5)
print("rest segments (>=30 frames ~1.5 s, ptp<1mm su finestra 1 s):")
def hp_std(x):
    # rumore: detrend lineare
    k=np.arange(len(x)); p=np.polyfit(k,x,1); return np.std(x-np.polyval(p,k),ddof=2), np.std(np.diff(x),ddof=1)/np.sqrt(2)
for a,b in segs:
    ctl = (a>=i0 and b<=i1); tag="CONTROLLATO" if ctl else ("NON controllato (PWM off)" if a>i1 else "misto")
    sl=slice(a,b+1)
    xr,yr=d['x_raw_mm'][sl],d['y_raw_mm'][sl]
    sx,dx_=hp_std(xr); sy,dy_=hp_std(yr)
    xf,yf=d['x_filt_mm'][sl],d['y_filt_mm'][sl]
    print(f"[{a}-{b}] t={t[a]:.1f}-{t[b]:.1f} ({t[b]-t[a]:.1f}s) {tag}")
    print(f"   pos filt mean=({xf.mean():.2f},{yf.mean():.2f}) err(target-pos)=({tgt[0]-xf.mean():+.2f},{tgt[1]-yf.mean():+.2f}) mm; deriva x {xr[-1]-xr[0]:+.2f} y {yr[-1]-yr[0]:+.2f} mm")
    print(f"   rumore pos RAW: std detrend (x,y)=({sx:.3f},{sy:.3f}) mm ; std(diff)/sqrt2=({dx_:.3f},{dy_:.3f}) ; ptp=({np.ptp(xr):.2f},{np.ptp(yr):.2f}); filt std detrend=({hp_std(xf)[0]:.3f},{hp_std(yf)[0]:.3f})")
    print(f"   vel filt: mean=({d['vx_mm_s'][sl].mean():+.3f},{d['vy_mm_s'][sl].mean():+.3f}) std=({d['vx_mm_s'][sl].std(ddof=1):.3f},{d['vy_mm_s'][sl].std(ddof=1):.3f}) mm/s ; p99|v|=({np.percentile(np.abs(d['vx_mm_s'][sl]),99):.2f},{np.percentile(np.abs(d['vy_mm_s'][sl]),99):.2f})")
    r,p_=d['roll_cmd_deg'][sl],d['pitch_cmd_deg'][sl]
    print(f"   cmd inviato(log): roll mean={r.mean():+.3f} (rel trim {r.mean()-2.0:+.3f}) std={r.std(ddof=1):.3f} ; pitch mean={p_.mean():+.3f} (rel trim {p_.mean()+0.9:+.3f}) std={p_.std(ddof=1):.3f}")
    rp,pp=o['roll_pre'][sl],o['pitch_pre'][sl]
    print(f"   pre-comp (ricostruito): roll mean={np.nanmean(rp):+.3f} std={np.nanstd(rp,ddof=1):.4f}; pitch mean={np.nanmean(pp):+.3f} std={np.nanstd(pp,ddof=1):.4f} | termini: kp*e std=({np.nanstd(o['pterm_y'][sl],ddof=1):.4f},{np.nanstd(o['pterm_x'][sl],ddof=1):.4f}) kd*v std=({np.nanstd(o['dterm_y'][sl],ddof=1):.4f},{np.nanstd(o['dterm_x'][sl],ddof=1):.4f}) (y/roll, x/pitch)")
    print(f"   comp-offset (log - pre): roll mean {np.nanmean(r-rp):+.3f}, pitch mean {np.nanmean(p_-pp):+.3f}; dir ricostruita roll/pitch (a fine seg)={o['dirr'][b]:.0f}/{o['dirp'][b]:.0f}")
