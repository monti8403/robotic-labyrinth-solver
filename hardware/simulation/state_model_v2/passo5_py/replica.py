"""Replica qualitativa delle corse M3 del 07/12 (171330 stabile fuori centro, 172313 ciclo limite)."""
import numpy as np
from sim import simulate
AX = {'roll (y)': dict(b=2.65, ds=0.45, lo=-8, hi=4), 'pitch (x)': dict(b=2.25, ds=0.45, lo=-6.9, hi=5.1)}
RUNS = {'#1 171330': dict(kp=0.035, ki=0.0, kd=0.0275, il=25, hy=0.40, B={'roll (y)': 1.2, 'pitch (x)': 1.0}),
        '#2 172313': dict(kp=0.050, ki=0.006, kd=0.038, il=200, hy=0.35, B={'roll (y)': 1.6, 'pitch (x)': 1.4})}
x0 = np.array([-60, -40, -20, 20, 40, 60] * 2, float); side = np.repeat([-1.0, 1.0], 6)
import sys
for LL in [0.121, 0.170, 0.200, 0.230]:
  print("L =", LL)
  for rn, r in RUNS.items():
      for an, a in AX.items():
          p = dict(kp=r['kp'], ki=r['ki'], kd=r['kd'], il=r['il'], hy=r['hy'], ez=np.inf, B=r['B'][an],
                   trim_err=0.0, L=LL, x0=x0, side=side, **a)
          m = simulate(p, t_end=60, t_win=20, seed=1)
          print(f"{rn} {an}: |x| finale {np.round(np.abs(m['final']),1)}  p2p {np.round(m['p2p'],1)}  sat {np.round(m['sat'],2)} persa {m['lost'].sum()}")
