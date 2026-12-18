"""Travel-segment metrics for the Dec 13 evening MDF runs (follow-up 2).

Usage: python docs/review_20261213_travel_metrics.py <dir with closedloop_enrico_20261213_{170143,171820,172516}.csv>
Segments are TL->BR traversals delimited by the goal_reached / trim columns of the self-describing CSV.
Push = net command (minus trim) projected on the direction to the carrot; image x <- -pitch, y <- +roll.
"""
import sys, numpy as np
segs = [("A cascade FF0", "170143", 76.4, 184.9), ("B classic", "170143", 247.0, 331.0),
        ("C cascade fast", "171820", 0.0, 82.2), ("D cascade FF1", "172516", 21.5, 121.5)]
for name, f, t0, t1 in segs:
    a = np.genfromtxt(f"{sys.argv[1]}/closedloop_enrico_20261213_{f}.csv", delimiter=",", names=True, dtype=None, encoding="utf-8")
    m = (a["t_s"] >= t0) & (a["t_s"] <= t1) & (a["ball_found"] == 1) & (a["wp_x_mm"] >= 0)
    b = a[m]; t = b["t_s"]; dur = t1 - t0
    kp, kd = float(b["kp"][0]), float(b["kd"][0])
    ex = b["wp_x_mm"] - b["x_filt_mm"]; ey = b["wp_y_mm"] - b["y_filt_mm"]
    vx, vy = b["vx_mm_s"], b["vy_mm_s"]; v = np.hypot(vx, vy)
    cx = -(b["pitch_cmd_deg"] - b["pitch_trim_deg"]); cy = b["roll_cmd_deg"] - b["roll_trim_deg"]
    cont = np.diff(t) < 0.3
    flips = (np.sum(abs(np.diff(b["roll_cmd_deg"]))[cont] > 2) + np.sum(abs(np.diff(b["pitch_cmd_deg"]))[cont] > 2)) / dur
    sat = int(np.sum((abs(b["roll_cmd_deg"]) > 5.98) | (abs(b["pitch_cmd_deg"]) > 5.98)))
    e = np.hypot(ex, ey)
    # stalls and breakaways
    stalled = 0; longest = 0; run = 0; still = 0; peaks = []; brk_push = []
    n = e + 1e-9; push = (cx * ex + cy * ey) / n
    for i in range(1, len(t)):
        dt = t[i] - t[i-1]
        if v[i] < 5 and e[i] > 15 and cont[i-1]: run += dt
        else:
            stalled += run if run >= 3 else 0; longest = max(longest, run); run = 0
        if v[i] < 5 and cont[i-1]: still += dt
        else:
            if still >= 2:
                w = (t >= t[i]) & (t < t[i] + 1.5)
                if v[w].max() > 30: peaks.append(v[w].max()); brk_push.append(push[i-1])
            still = 0
    stalled += run if run >= 3 else 0; longest = max(longest, run)
    acc = np.abs(np.gradient(v, t))
    st = (v > 15) & (v < 60) & (acc < 150) & (e > 15)
    mov = (v > 15) & (e > 15)
    xmaj = abs(ex) >= abs(ey)
    eM = np.where(xmaj, ex, ey); vM = np.where(xmaj, vx, vy); cM = np.where(xmaj, cx, cy); cm = np.where(xmaj, cy, cx)
    brake = mov & ((kp * eM - kd * vM) * eM < 0)
    minor = mov & (abs(cm) > abs(cM))
    print(f"{name:15s} {dur:5.1f}s | flips {flips:4.2f}/s sat {sat:3d} | stalled {100*stalled/dur:3.0f}% longest {longest:4.1f}s | breakaways {len(peaks)} peak med {np.median(peaks) if peaks else 0:3.0f} max {max(peaks) if peaks else 0:3.0f} mm/s"
          f" | push at breakaway {np.median(brk_push) if brk_push else float('nan'):.2f} vs rolling {np.median(push[st]):.2f} deg | moving {100*mov.sum()/len(t):3.0f}% of frames, brake {100*brake.sum()/max(1,mov.sum()):3.0f}%, minor>major {100*minor.sum()/max(1,mov.sum()):3.0f}% | v moving med {np.median(v[mov]):3.0f} | start ({b['x_filt_mm'][0]:.0f},{b['y_filt_mm'][0]:.0f})")
