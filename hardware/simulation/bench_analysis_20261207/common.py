import csv, numpy as np
import os; D = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "..", "..", "docs", "bench_data") + os.sep  # raw CSVs from exp/2026-12-02-paper-maze-e2e
A = os.path.dirname(os.path.abspath(__file__)) + os.sep  # reduced CSVs and outputs live next to the scripts
R1 = D + "closedloop_enrico_20261207_171330.csv"
R2 = D + "closedloop_enrico_20261207_172313.csv"
def load(path):
    rows = list(csv.DictReader(open(path)))
    cols = {k: np.array([float(r[k]) for r in rows]) for k in rows[0]}
    return cols
def pct(x, qs=(50, 90, 95)):
    return {q: float(np.percentile(x, q)) for q in qs}

def pwm_window(d):
    """(i0,i1) righe con PWM attivo (scrittura seriale > 0): segmento contiguo piu' lungo."""
    pw=d['t_uart_write_ms']>0.0004
    best=(0,0);s=None
    for i in range(len(pw)+1):
        on = i<len(pw) and pw[i]
        if on and s is None: s=i
        if (not on) and s is not None:
            if i-1-s>best[1]-best[0]: best=(s,i-1)
            s=None
    return best
