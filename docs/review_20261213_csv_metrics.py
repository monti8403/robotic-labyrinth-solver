"""Per-run metrics for closed-loop CSVs (follow-up to the Dec 13 review).

Usage: python docs/review_20261213_csv_metrics.py docs/bench_data/closedloop_*.csv
Active rows = ball found and a target set (wp_x_mm >= 0). Gaps > 0.3 s between
active rows end a stall, so stalls are never bridged across a lost ball or a hand reset.
"""
import os
import sys

import numpy as np


def metrics(path):
    a = np.genfromtxt(path, delimiter=",", names=True)
    b = a[(a["wp_x_mm"] >= 0) & (a["ball_found"] == 1)]
    t = b["t_s"]
    dur = t[-1] - t[0]
    r, p = b["roll_cmd_deg"], b["pitch_cmd_deg"]
    cont = np.diff(t) < 0.3
    flips = (np.sum(abs(np.diff(r))[cont] > 2) + np.sum(abs(np.diff(p))[cont] > 2)) / dur
    sat = int(np.sum((abs(r) > 5.98) | (abs(p) > 5.98)))
    v = np.hypot(b["vx_mm_s"], b["vy_mm_s"])
    e = np.hypot(b["wp_x_mm"] - b["x_filt_mm"], b["wp_y_mm"] - b["y_filt_mm"])
    # stall = speed < 5 mm/s while target > 15 mm away, for >= 3 s
    stalled, longest, run = 0.0, 0.0, 0.0
    peaks = []  # peak speed within 1.5 s after a >= 2 s standstill
    still_run = 0.0
    for i in range(1, len(t)):
        dt = t[i] - t[i - 1]
        if v[i] < 5 and e[i] > 15 and cont[i - 1]:
            run += dt
        else:  # a gap (ball lost / target cleared / hand repositioning) ends the stall
            stalled += run if run >= 3 else 0.0
            longest = max(longest, run)
            run = 0.0
        if v[i] < 5 and cont[i - 1]:
            still_run += dt
        else:
            if still_run >= 2:
                w = (t >= t[i]) & (t < t[i] + 1.5)
                if v[w].max() > 30:
                    peaks.append(v[w].max())
            still_run = 0.0
    stalled += run if run >= 3 else 0.0
    longest = max(longest, run)
    return dur, flips, sat, 100 * stalled / dur, longest, peaks


if __name__ == "__main__":
    print("run                 dur[s] flips[/s] sat stalled[%] longest[s] breakaway peak[mm/s]")
    for f in sys.argv[1:]:
        dur, flips, sat, st, lg, pk = metrics(f)
        pk_s = f"{max(pk):.0f} (n={len(pk)})" if pk else "-"
        print(f"{os.path.basename(f)[-19:-4]:18s} {dur:6.1f} {flips:9.2f} {sat:3d} {st:10.0f} {lg:10.1f} {pk_s}")
