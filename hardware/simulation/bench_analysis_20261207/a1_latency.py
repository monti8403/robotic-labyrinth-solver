import csv, sys, numpy as np
import os; D = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "..", "..", "docs", "bench_data") + os.sep  # raw CSVs from exp/2026-12-02-paper-maze-e2e
rows = list(csv.DictReader(open(D+"step_latency_20261207_163813.csv")))
for r in rows:
    for k in ("trial","delta_deg","t_cmd_s","ack_rtt_ms","t_frame_s","delay_ms","frames_after_cmd","frames_skipped","baseline_n","noise_mean","noise_std","threshold","peak_score","detected","valid"):
        r[k]=float(r[k])
# inversion flag: same direction as previous trial on same axis
last = {}
for r in rows:
    prev = last.get(r["axis"])
    r["inv"] = None if prev is None else int(prev == r["direction"])
    last[r["axis"]] = r["direction"]

def stats(x):
    x=np.asarray(x,float)
    if len(x)==0: return "n/a"
    q1,q3=np.percentile(x,[25,75]); iqr=q3-q1
    out=[v for v in x if v>q3+1.5*iqr or v<q1-1.5*iqr]
    return (f"N={len(x)} med={np.median(x):.1f} mean={x.mean():.1f} std={x.std(ddof=1) if len(x)>1 else 0:.1f} min={x.min():.1f} "
            f"p90={np.percentile(x,90):.1f} p95={np.percentile(x,95):.1f} max={x.max():.1f} outl(1.5IQR)={[round(v,1) for v in out]}")
print("valid/detected:", sum(r['valid'] for r in rows), sum(r['detected'] for r in rows), "timeouts:", [int(r['trial']) for r in rows if r['detected']==0])
det=[r for r in rows if r['detected']==1]
print("ALL", stats([r['delay_ms'] for r in det]))
for ax in ("roll","pitch"):
    print(ax, stats([r['delay_ms'] for r in det if r['axis']==ax]))
    for d in ("up","down"):
        g=[r for r in rows if r['axis']==ax and r['direction']==d]
        gd=[r for r in g if r['detected']==1]
        print(f"  {ax}/{d}: trials={len(g)} miss={len(g)-len(gd)}  ", stats([r['delay_ms'] for r in gd]))
print("--- by inversion (same dir as previous trial on that axis => reversal)")
for inv in (0,1,None):
    g=[r for r in rows if r['inv']==inv]
    gd=[r for r in g if r['detected']==1]
    print(f" inv={inv}: trials={len(g)} miss={len(g)-len(gd)} ", stats([r['delay_ms'] for r in gd]))
    for ax in ("roll","pitch"):
        gg=[r for r in gd if r['axis']==ax]
        print(f"     {ax}: ", stats([r['delay_ms'] for r in gg]))
print("--- per trial")
for r in rows:
    print(int(r['trial']), r['axis'], r['direction'], "inv=",r['inv'], "delay=",r['delay_ms'], "frames=",int(r['frames_after_cmd']), "peak/thr=", round(r['peak_score'],1), round(r['threshold'],1), r['note'])
# frame timing of hits
# time spacing between trials / t_frame - t_cmd vs frames_after
fa=[(r['delay_ms'], r['frames_after_cmd']) for r in det]
print("delay vs frames:", sorted(fa))
print("ack_rtt stats", stats([r['ack_rtt_ms'] for r in rows]))
# excluding trials with weak peak (peak < 1.5 thr)
print("--- detected with peak_score/threshold<2 (marginal motion):", [(int(r['trial']),r['axis'],r['direction'],r['inv'],r['delay_ms'],round(r['peak_score']/r['threshold'],2)) for r in det if r['peak_score']/r['threshold']<2])
