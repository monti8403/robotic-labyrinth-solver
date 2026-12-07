from common import *
import csv
for nm,src,out in (("R1",R1,"run1_171330_ridotto.csv"),("R2",R2,"run2_172313_ridotto.csv")):
    d=load(src); n=len(d['t_s']); i0,i1=pwm_window(d)
    pw=np.zeros(n,int); pw[i0:i1+1]=1
    with open(A+out,"w",newline="") as fh:
        w=csv.writer(fh)
        w.writerow(["t_s","t_cmd_s","t_frame_s","ball_found","x_raw_mm","y_raw_mm","wp_x_mm","wp_y_mm","roll_cmd_deg","pitch_cmd_deg","pwm_active","failsafe"])
        for k in range(n):
            w.writerow([f"{d['t_s'][k]:.4f}", f"{d['t_s'][k]+d['t_total_pc_ms'][k]/1000:.4f}", f"{d['t_s'][k]+d['t_capture_ms'][k]/1000:.4f}",
                        int(d['ball_found'][k]), d['x_raw_mm'][k], d['y_raw_mm'][k], d['wp_x_mm'][k], d['wp_y_mm'][k], d['roll_cmd_deg'][k], d['pitch_cmd_deg'][k], pw[k], int(d['failsafe'][k])])
    print(nm,"scritto",out,n,"righe; pwm_active righe",int(pw.sum()),"(righe",i0,"-",i1,")")
    # sanity: t_cmd > t_frame, differenze
    dd=(d['t_total_pc_ms']-d['t_capture_ms'])
    print("  t_cmd-t_frame = t_frame_to_cmd: min/med/max ms",dd.min(),np.median(dd),dd.max())
    # glitch outliers (rilevazioni isolate sbagliate)
    f=d['ball_found']==1; x,y=d['x_raw_mm'],d['y_raw_mm']; g=[]
    for k in range(i0+1,i1):
        if f[k-1] and f[k] and f[k+1]:
            ex_=abs(x[k]-0.5*(x[k-1]+x[k+1])); ey_=abs(y[k]-0.5*(y[k-1]+y[k+1])); nb=np.hypot(x[k+1]-x[k-1],y[k+1]-y[k-1])
            if max(ex_,ey_)>15 and nb<0.6*np.hypot(ex_,ey_)*2: g.append((k,round(d['t_s'][k],2),round(x[k],1),round(y[k],1)))
    print("  rilevazioni isolate anomale (salto>15 mm e ritorno) nella finestra PWM:",len(g),g[:12])
