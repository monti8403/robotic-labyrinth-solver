from common import *
from scipy.stats import mannwhitneyu
for name, p in (("R1",R1),("R2",R2)):
    d = load(p)
    n=len(d['t_s'])
    print(name, "N", n, "t range", d['t_s'][0], d['t_s'][-1])
    for k in ("dt_ms","t_capture_ms","t_queue_ms","t_proc_ms","t_frame_to_cmd_ms","t_total_pc_ms","uart_ack_rtt_ms"):
        x=d[k][1:] if k in("dt_ms","t_capture_ms","t_total_pc_ms") else d[k][1:]
        print(f"  {k:20s} mean={x.mean():.2f} med={np.median(x):.2f} p90={np.percentile(x,90):.2f} p95={np.percentile(x,95):.2f} max={x.max():.2f} std={x.std(ddof=1):.2f}")
    # check t_s diff vs dt
    dts=np.diff(d['t_s'])*1000
    print("  diff(t_s)ms mean", dts.mean(), "p95", np.percentile(dts,95), " dt_ms[1:] mean", d['dt_ms'][1:].mean())
    # t_s[k]+t_capture[k]  vs t_s[k+1]
    te = d['t_s']+d['t_capture_ms']/1000
    print("  max |t_end[k]-t_start[k+1]| ms:", np.abs(te[:-1]-d['t_s'][1:]).max()*1000)
    print("  dt_ms - t_capture_ms: mean", (d['dt_ms']-d['t_capture_ms'])[1:].mean(), "max abs", np.abs(d['dt_ms']-d['t_capture_ms'])[1:].max())
    # check capture vs total
    print("  t_total - t_capture - t_frame_to_cmd: max abs", np.abs(d['t_total_pc_ms']-d['t_capture_ms']-d['t_frame_to_cmd_ms']).max())
    print("  uart_ack_rtt valid frac", (d['uart_ack_rtt_ms']>0).mean(), "median valid", np.median(d['uart_ack_rtt_ms'][d['uart_ack_rtt_ms']>0]) if (d['uart_ack_rtt_ms']>0).any() else None)
    # frame_period excluding first
    x=d['dt_ms'][1:]
    print("  dt>100ms count:", (x>100).sum(), "dt>70:", (x>70).sum(), "max", x.max())
    # dt when ball found vs not
    f=d['ball_found'][1:]==1
    print("  dt_ms found mean/med", x[f].mean(), np.median(x[f]), " not found", x[~f].mean() if (~f).any() else None)
