from common import *
from recon import *
from scipy.signal import find_peaks
d=load(R2); n=len(d['t_s']); t=d['t_s']; o=recon(d,P2,reset_rows=(pwm_window(d)[0],))
a,b=341,747   # blocco continuo di controllo attivo (esclude le 2 righe finali del reset di arresto PWM)
sl=slice(a,b+1); f=d['ball_found'][sl]==1
print(f"blocco attivo righe {a}-{b} t={t[a]:.2f}-{t[b]:.2f} ({t[b]-t[a]:.1f} s), found {f.mean()*100:.1f}% ({int(f.sum())}/{len(f)}), failsafe righe {int(d['failsafe'][sl].sum())}")
x=d['x_filt_mm'][sl]; y=d['y_filt_mm'][sl]
print(f" range x_filt [{x.min():.1f},{x.max():.1f}] y_filt [{y.min():.1f},{y.max():.1f}]  target ({d['wp_x_mm'][a]},{d['wp_y_mm'][a]})")
print(f" file intero (solo found&PWM): x[{d['x_filt_mm'][129:750][d['ball_found'][129:750]==1].min():.1f},{d['x_filt_mm'][129:750][d['ball_found'][129:750]==1].max():.1f}] y[{d['y_filt_mm'][129:750][d['ball_found'][129:750]==1].min():.1f},{d['y_filt_mm'][129:750][d['ball_found'][129:750]==1].max():.1f}]")
# interpolazione su griglia uniforme per FFT/autocorr
tt=t[sl]; dt=0.048; tg=np.arange(tt[0],tt[-1],dt)
def interp(v): return np.interp(tg,tt,v)
xg,yg=interp(x),interp(y)
ex=d['wp_x_mm'][a]-xg; ey=d['wp_y_mm'][a]-yg
rollc=interp(d['roll_cmd_deg'][sl])-2.0; pitchc=interp(d['pitch_cmd_deg'][sl])+0.9
def dom(sig,name):
    s=sig-np.mean(sig); w=np.hanning(len(s)); N=8*len(s)
    F=np.abs(np.fft.rfft(s*w,N)); fr=np.fft.rfftfreq(N,dt)
    k=np.argmax(F[(fr>0.2)&(fr<8)])+np.argmax(fr>0.2)
    # autocorr peak
    ac=np.correlate(s,s,'full')[len(s)-1:]; ac/=ac[0]
    pk,_=find_peaks(ac); 
    per_ac=pk[0]*dt if len(pk) else float('nan')
    return fr[k], per_ac
for nme,sig in (("x_filt",xg),("y_filt",yg),("roll_cmd",rollc),("pitch_cmd",pitchc)):
    fr,pac=dom(sig,nme); print(f" {nme:9s}: freq FFT={fr:.3f} Hz (T={1/fr:.2f} s); autocorr 1o picco T={pac:.2f} s")
# ampiezza
for nme,sig in (("x_filt",xg),("y_filt",yg)):
    s=sig-np.mean(sig); print(f" ampiezza {nme}: rms={s.std():.1f} mm, semi-ptp(p5-p95)={(np.percentile(s,95)-np.percentile(s,5))/2:.1f} mm, ptp={np.ptp(s):.1f}; per terzi temporali rms:",[round(c.std(),1) for c in np.array_split(s,3)])
for nme,sig in (("roll_cmd(rel trim)",rollc),("pitch_cmd(rel trim)",pitchc)):
    s=sig-np.mean(sig); print(f" ampiezza {nme}: rms={s.std():.2f} deg, semi-ptp={(np.percentile(s,95)-np.percentile(s,5))/2:.2f}, mean={np.mean(sig):+.2f}")
# fase: lag di max correlazione tra comando e posizione
def lagcorr(u,v,maxlag=40):
    u=u-u.mean(); v=v-v.mean(); best=(0,-2)
    res=[]
    for L in range(-maxlag,maxlag+1):
        if L>=0: c=np.corrcoef(u[:len(u)-L],v[L:])[0,1]
        else: c=np.corrcoef(u[-L:],v[:len(v)+L])[0,1]
        res.append((L,c))
    return res
for nme,u,v in (("roll_cmd -> y","roll","y"),("pitch_cmd -> x","pitch","x")):
    uu=rollc if u=="roll" else pitchc; vv=yg if v=="y" else xg
    res=lagcorr(uu,vv); Lb,cb=max(res,key=lambda z:z[1]); Lm,cm=min(res,key=lambda z:z[1])
    fr,_=dom(vv,'');
    print(f" {nme}: max corr {cb:+.2f} a lag {Lb*dt*1000:.0f} ms (cmd anticipa pos se >0); min corr {cm:+.2f} a lag {Lm*dt*1000:.0f} ms ; T={1/fr:.2f}s -> fase(max-corr) = {360*Lb*dt*fr:.0f} deg")
# fase tra posizione e comando via FFT cross-spectrum alla frequenza dominante
def phase_at(u,v,fr):
    u=u-u.mean(); v=v-v.mean(); tt_=np.arange(len(u))*dt
    cu=np.sum(u*np.exp(-2j*np.pi*fr*tt_)); cv=np.sum(v*np.exp(-2j*np.pi*fr*tt_))
    return np.degrees(np.angle(cv/cu))
for nme,uu,vv in (("roll_cmd->y",rollc,yg),("pitch_cmd->x",pitchc,xg)):
    fr,_=dom(vv,'')
    print(f" fase a {fr:.3f}Hz di {nme}: pos rispetto a cmd = {phase_at(uu,vv,fr):+.0f} deg (negativo = pos in ritardo)")
# fase del comando rispetto all'errore (x: ux=-(pitch)): errore e = target-pos
for nme,uu,e_ in (("roll->ey",rollc,ey),("-pitch->ex",-pitchc,ex)):
    fr,_=dom(e_,'')
    print(f" fase a {fr:.3f}Hz comando rispetto all'errore {nme}: cmd - e = {phase_at(e_,uu,fr):+.0f} deg (0 = P puro; anticipo >0 = effetto D)")
# saturazione
for nme,ch in (("roll","roll_cmd_deg"),("pitch","pitch_cmd_deg")):
    c=d[ch][sl]; print(f" saturazione {nme}: |cmd|>=5.99: {(np.abs(c)>=5.99).mean()*100:.1f}% righe ; |cmd|>=5.5: {(np.abs(c)>=5.5).mean()*100:.1f}%; cmd min/max {c.min():.2f}/{c.max():.2f}")
upre=np.abs(o['uy'][sl]); upx=np.abs(o['ux'][sl])
print(f" uscita PID prima della somma trim/comp: |uy|>=5.99: {(np.nanmean(upre>=5.99))*100:.1f}%  |ux|>=5.99: {(np.nanmean(upx>=5.99))*100:.1f}%  (ux,uy rms {np.nanstd(o['ux'][sl]):.2f},{np.nanstd(o['uy'][sl]):.2f})")
# integrale
Ix,Iy=o['Ix'][a:b+1],o['Iy'][a:b+1]
print(f" integrale ricostruito: Ix min/max {Ix.min():.1f}/{Ix.max():.1f}, Iy min/max {Iy.min():.1f}/{Iy.max():.1f} [mm*s]; limite 200; |I|>=199: x {(np.abs(Ix)>=199).mean()*100:.1f}% y {(np.abs(Iy)>=199).mean()*100:.1f}%; ki*I max: x {0.006*np.abs(Ix).max():.2f} deg y {0.006*np.abs(Iy).max():.2f} deg; I finale ({Ix[-1]:.1f},{Iy[-1]:.1f})")
Ixa,Iya=o['Ix'][129:750],o['Iy'][129:750]
print(f"   (intero blocco PWM) |Ix|max {np.abs(Ixa).max():.1f} |Iy|max {np.abs(Iya).max():.1f}")
# andamento integrale a 5s
for tmark in (17,20,23,26,29,32,35,36.8):
    k=int(np.argmin(np.abs(t-tmark))); print(f"   t={t[k]:.1f}: Ix={o['Ix'][k]:+.1f} Iy={o['Iy'][k]:+.1f}  ki*I=({0.006*o['Ix'][k]:+.2f},{0.006*o['Iy'][k]:+.2f}) deg")
# flip nel blocco
for ax,key in (("roll","dirr"),("pitch","dirp")):
    dr=o[key][a:b+1]; nf=int(((dr[1:]!=dr[:-1])&(dr[1:]!=0)&(dr[:-1]!=0)).sum()); print(f" flip compensatore {ax} nel blocco: {nf} in {t[b]-t[a]:.1f} s ({nf/(t[b]-t[a]):.1f}/s)")
    cmd=d['roll_cmd_deg' if ax=='roll' else 'pitch_cmd_deg'][a:b+1]; j=np.abs(np.diff(cmd)); print(f"   salti cmd >1 deg nel blocco {int((j>1).sum())}, >=1.0: {int((j>=1).sum())}")
# conteggi alternativi per confrontare 145/239
for ax,ch in (("roll","roll_cmd_deg"),("pitch","pitch_cmd_deg")):
    c=d[ch]; j=np.abs(np.diff(c)); print(f" {ax} file intero: >1.0={int((j>1).sum())} >=1.0={int((j>=1).sum())} >1.5={int((j>1.5).sum())}; solo righe found-both: {int(((j>1)&(d['ball_found'][1:]==1)&(d['ball_found'][:-1]==1)).sum())}; escludendo failsafe: {int(((j>1)&(d['failsafe'][1:]==0)&(d['failsafe'][:-1]==0)).sum())}")
