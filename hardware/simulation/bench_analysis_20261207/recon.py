"""Ricostruzione uscita PID pre-compensatore e compensatore, identica a src/control.py + main.py."""
import numpy as np
class PID:
    def __init__(s,kp,ki,kd,limit,ilim): s.kp,s.ki,s.kd,s.limit,s.ilim=kp,ki,kd,abs(limit),abs(ilim); s.I=0.0
    def reset(s): s.I=0.0
    def update(s,e,v,dt):
        p=s.kp*e; dterm=-s.kd*v
        prop=max(-s.ilim,min(s.ilim,s.I+e*dt))
        uu=p+s.ki*prop+dterm
        if -s.limit<=uu<=s.limit: s.I=prop
        elif (uu>s.limit and e<0) or (uu<-s.limit and e>0): s.I=prop
        u=p+s.ki*s.I+dterm
        return max(-s.limit,min(s.limit,u)), p, dterm
class Comp:
    def __init__(s,b,h): s.b=max(0.,b); s.h=max(0.,h); s.dir=0; s.anchor=None
    def reset(s): s.dir=0; s.anchor=None
    def apply(s,c):
        if s.b<=1e-9: return c
        if s.anchor is None: s.anchor=c; return c
        eps=1e-12
        if s.dir==0:
            dl=c-s.anchor
            if dl>=s.h-eps: s.dir=1; s.anchor=c
            elif dl<=-s.h+eps: s.dir=-1; s.anchor=c
            else: return c
        elif s.dir>0:
            if c>s.anchor: s.anchor=c
            elif c<=s.anchor-s.h+eps: s.dir=-1; s.anchor=c
        else:
            if c<s.anchor: s.anchor=c
            elif c>=s.anchor+s.h-eps: s.dir=1; s.anchor=c
        return c+0.5*s.b*s.dir
def recon(d,P,reset_rows=()):
    """P: kp,ki,kd,ilim,tmax,rtrim,ptrim,br,bp,hyst. Restituisce dict di array."""
    n=len(d['t_s'])
    px=PID(P['kp'],P['ki'],P['kd'],P['tmax'],P['ilim']); py=PID(P['kp'],P['ki'],P['kd'],P['tmax'],P['ilim'])
    cr=Comp(P['br'],P['hyst']); cp=Comp(P['bp'],P['hyst'])
    out={k:np.full(n,np.nan) for k in ("ux","uy","roll_pre","pitch_pre","roll_rec","pitch_rec","Ix","Iy","dirr","dirp","pterm_x","pterm_y","dterm_x","dterm_y","ex","ey")}
    out['updated']=np.zeros(n,bool)
    lr,lp=None,None
    nr,np_=P['rtrim'],P['ptrim']
    for i in range(n):
        if i in reset_rows: px.reset(); py.reset(); cr.reset(); cp.reset()
        found=d['ball_found'][i]==1; fs=d['failsafe'][i]==1
        wpv=d['wp_x_mm'][i]>=0
        if fs:
            px.reset(); py.reset(); cr.reset(); cp.reset(); roll,pitch=nr,np_
        elif found and wpv:
            ex=d['wp_x_mm'][i]-d['x_filt_mm'][i]; ey=d['wp_y_mm'][i]-d['y_filt_mm'][i]
            dt=max(1e-4,d['dt_ms'][i]/1000)
            ux,pxt,pxd=px.update(ex,d['vx_mm_s'][i],dt); uy,pyt,pyd=py.update(ey,d['vy_mm_s'][i],dt)
            rp=uy+P['rtrim']; pp=-ux+P['ptrim']
            roll=cr.apply(rp); pitch=cp.apply(pp)
            roll=max(-P['tmax'],min(P['tmax'],roll)); pitch=max(-P['tmax'],min(P['tmax'],pitch))
            out['ux'][i],out['uy'][i],out['roll_pre'][i],out['pitch_pre'][i]=ux,uy,rp,pp
            out['pterm_x'][i],out['pterm_y'][i],out['dterm_x'][i],out['dterm_y'][i]=pxt,pyt,pxd,pyd
            out['ex'][i],out['ey'][i]=ex,ey
            out['updated'][i]=True
        elif (not found) and lr is not None:
            roll,pitch=lr,lp
        else:
            roll,pitch=nr,np_
        out['roll_rec'][i],out['pitch_rec'][i]=roll,pitch
        out['Ix'][i],out['Iy'][i]=px.I,py.I
        out['dirr'][i],out['dirp'][i]=cr.dir,cp.dir
        lr,lp=roll,pitch
    return out
P1=dict(kp=0.035,ki=0.0,kd=0.0275,ilim=25.0,tmax=6.0,rtrim=2.0,ptrim=-0.9,br=1.2,bp=1.0,hyst=0.40)
P2=dict(kp=0.050,ki=0.006,kd=0.038,ilim=200.0,tmax=6.0,rtrim=2.0,ptrim=-0.9,br=1.6,bp=1.4,hyst=0.35)
