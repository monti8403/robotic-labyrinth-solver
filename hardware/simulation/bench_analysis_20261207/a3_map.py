from common import *
from scipy.signal import savgol_filter
def accel(d,i0,i1,key_pos,wl=7):
    n=len(d['t_s']); f=(d['ball_found']==1)&(d['failsafe']==0)
    a=np.full(n,np.nan); dt=np.median(d['dt_ms'][1:])/1000
    k=i0
    while k<=i1:
        if not f[k]: k+=1; continue
        j=k
        while j+1<=i1 and f[j+1]: j+=1
        if j-k+1>=wl:
            seg=d[key_pos][k:j+1]
            a[k:j+1]=savgol_filter(seg,wl,2,deriv=2,delta=dt)
        k=j+1
    return a
for nm,p in (("R1",R1),("R2",R2)):
    d=load(p); i0,i1=pwm_window(d); n=len(d['t_s'])
    print(nm,"PWM window rows",i0,i1,"t",round(d['t_s'][i0],2),round(d['t_s'][i1],2))
    ax=accel(d,i0,i1,'x_raw_mm'); ay=accel(d,i0,i1,'y_raw_mm')
    roll=d['roll_cmd_deg']-2.0; pitch=d['pitch_cmd_deg']+0.9
    for lag in range(0,9):
        out=[]
        for cmdn,cmd,acc in (("roll~ay",roll,ay),("roll~ax",roll,ax),("pitch~ax",pitch,ax),("pitch~ay",pitch,ay)):
            ks=[k for k in range(max(i0,lag),i1+1) if not np.isnan(acc[k])]
            c=np.array([cmd[k-lag] for k in ks]); a=np.array([acc[k] for k in ks])
            r=np.corrcoef(c,a)[0,1]; sl=np.polyfit(c,a,1)[0]
            out.append(f"{cmdn}: r={r:+.2f} sl={sl:+.0f}")
        print(f"  lag {lag}:", " | ".join(out))
