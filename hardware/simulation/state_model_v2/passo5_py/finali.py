"""Confronto delle configurazioni finaliste: scenario nominale e dispersione realistica (5 seed)."""
import itertools, numpy as np
from sim import simulate
from search import AX
C = {'A kp.025 kd.025 ki.003 il200 hy.2 B3.0/3.0': (0.025, 0.003, 0.025, 200, 0.2, 3.0, 3.0),
     'B kp.020 kd.024 ki.005 il100 hy.2 B3.3/3.0': (0.020, 0.005, 0.024, 100, 0.2, 3.3, 3.0),
     'C kp.025 kd.025 ki.005 il200 hy.4 B3.0/3.0': (0.025, 0.005, 0.025, 200, 0.4, 3.0, 3.0),
     'A0 come A ma ki=0': (0.025, 0.0, 0.025, 200, 0.2, 3.0, 3.0),
     'D progetto v2 .0294/.0028/.0231 il25 B3.0': (0.0294, 0.0028, 0.0231, 25, 0.4, 3.0, 3.0),
     'corsa #1 (.035/0/.0275 B1.2/1.0)': (0.035, 0.0, 0.0275, 25, 0.4, 1.2, 1.0),
     'corsa #2 (.05/.006/.038 il200 B1.6/1.4)': (0.05, 0.006, 0.038, 200, 0.35, 1.6, 1.4)}
SETS = {'nominale': list(itertools.product([-30, -50, 30, 50], [-1, 1], [0.22], [0.0], [0.0], [0.45])),
        'dispersione': list(itertools.product([-30, -50, 30, 50], [-1, 1], [0.17, 0.22, 0.27], [-0.25, 0.25], [-0.25, 0.25], [0.3, 0.45, 0.6]))}
for sn, S in SETS.items():
    print(f'== {sn} ({len(S)} scenari x 5 seed): mediana / 90%% / max di max|e| [mm], mediana / max p2p, %% entro 8 mm, saturazione, perse')
    for cn, (kp, ki, kd, il, hy, Br, Bp) in C.items():
        line = f'{cn:45s}'
        for ax, B in (('roll', Br), ('pitch', Bp)):
            a = AX[ax]; mx = []; pp = []; sat = []; lost = 0
            for seed in range(5):
                p = dict(kp=kp, ki=ki, kd=kd, il=il, hy=hy, ez=np.inf, B=B, lo=a['lo'], hi=a['hi'],
                         x0=np.array([s[0] for s in S], float), side=np.array([s[1] for s in S], float),
                         L=np.array([s[2] for s in S]), b=a['b'] + np.array([s[3] for s in S]),
                         trim_err=np.array([s[4] for s in S]), ds=np.array([s[5] for s in S]))
                m = simulate(p, t_end=60, t_win=20, seed=seed + 10)
                mx += list(m['max_abs']); pp += list(m['p2p']); sat += list(m['sat']); lost += int(m['lost'].sum())
            mx = np.array(mx); pp = np.array(pp)
            line += f' | {ax} {np.median(mx):4.1f}/{np.percentile(mx,90):4.1f}/{mx.max():5.1f} p2p {np.median(pp):4.1f}/{pp.max():5.1f} in8 {np.mean(mx<=8)*100:3.0f}% sat {np.mean(sat)*100:3.1f}% perse {lost}'
        print(line)
