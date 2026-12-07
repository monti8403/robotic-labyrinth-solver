"""Ricerca robusta della configurazione PID (ki > 0) per asse, vettorizzata, 8 processi.
Uso: python search.py stage1   (griglia completa, scenari d'angolo)
     python search.py stage2   (sopravvissuti, tutti gli scenari, 3 seed)"""
import itertools, json, sys
import numpy as np
from multiprocessing import Pool
from sim import simulate, passes

AX = {'roll': dict(b=2.65, ds=0.45, lo=-8.0, hi=4.0), 'pitch': dict(b=2.25, ds=0.45, lo=-6.9, hi=5.1)}
L_NOM = 0.22        # ritardo puro equivalente che replica le corse del 07/12 (vedi RISULTATI)

GRID = dict(kp=[0.015, 0.02, 0.025, 0.03, 0.035], kdr=[0.6, 0.8, 1.0], ki=[0.001, 0.002, 0.003, 0.005, 0.008, 0.012],
            il=[25, 50, 100, 200, 300], hy=[0.2, 0.4, 0.6], ez=[np.inf, 10, 20, 30])
BCOMP = [0.0, 1.0, 1.5, 2.0, 2.5, 3.0]


def scen(full):
    if full:
        return list(itertools.product([-30, -50], [-1, 1], [0.17, 0.22, 0.27], [-0.5, 0, 0.5], [-0.5, 0, 0.5], [0.3, 0.6]))
    return list(itertools.product([-50], [-1, 1], [0.17, 0.27], [-0.5, 0.5], [-0.5, 0.5], [None]))


def run_chunk(args):
    cfgs, axis, full, seed = args
    S = scen(full); a = AX[axis]
    rows = [(c, s) for c in cfgs for s in S]
    p = {k: np.array([c[k] for c, _ in rows], float) for k in ['kp', 'ki', 'kd', 'il', 'hy', 'ez', 'B']}
    p.update(x0=np.array([s[0] for _, s in rows], float), side=np.array([s[1] for _, s in rows], float),
             L=np.array([s[2] for _, s in rows]), b=a['b'] + np.array([s[3] for _, s in rows]),
             trim_err=np.array([s[4] for _, s in rows]), lo=a['lo'], hi=a['hi'],
             ds=np.array([a['ds'] if s[5] is None else s[5] for _, s in rows]))
    m = simulate(p, t_end=45 if full else 35, t_win=20 if full else 15, seed=seed)
    ok = passes(m).reshape(len(cfgs), len(S))
    worst = m['max_abs'].reshape(len(cfgs), len(S)).max(1)
    wp2p = m['p2p'].reshape(len(cfgs), len(S)).max(1)
    return [dict(c, pass_frac=float(o.mean()), worst=float(w), worst_p2p=float(q)) for c, o, w, q in zip(cfgs, ok, worst, wp2p)]


def search(cfgs, axis, full, seeds=(0,), procs=8):
    out = []
    for seed in seeds:
        chunks = [(cfgs[i::procs * 4], axis, full, seed) for i in range(procs * 4)]
        with Pool(procs) as pool:
            res = [r for part in pool.map(run_chunk, chunks) for r in part]
        out.append(res)
    if len(seeds) == 1:
        return out[0]
    key = lambda r: tuple(r[k] for k in ['kp', 'ki', 'kd', 'il', 'hy', 'ez', 'B'])
    merged = {}
    for res in out:
        for r in res:
            m = merged.setdefault(key(r), dict(r, pass_frac=1.0, worst=0.0, worst_p2p=0.0))
            m['pass_frac'] = min(m['pass_frac'], r['pass_frac']); m['worst'] = max(m['worst'], r['worst'])
            m['worst_p2p'] = max(m['worst_p2p'], r['worst_p2p'])
    return list(merged.values())


if __name__ == '__main__':
    stage = sys.argv[1]
    if stage == 'stage1':
        base = [dict(kp=kp, kd=round(kp * r, 5), ki=ki, il=il, hy=hy, ez=ez)
                for kp, r, ki, il, hy, ez in itertools.product(*GRID.values())]
        for axis in AX:
            cfgs = [dict(c, B=B) for c in base for B in BCOMP]
            res = search(cfgs, axis, full=False)
            json.dump(res, open(f'stage1_{axis}.json', 'w'), default=float)
            print(axis, 'configurazioni', len(res), 'passano tutte', sum(r['pass_frac'] == 1 for r in res))
    else:
        G2 = dict(kp=[0.02, 0.025, 0.03], kdr=[1.0, 1.2, 1.4, 1.6], ki=[0.003, 0.005, 0.008], il=[100, 200, 300], hy=[0.2, 0.4])
        B2 = dict(roll=[2.7, 3.0, 3.3, 3.6, 4.0], pitch=[2.4, 2.7, 3.0, 3.3, 3.6])
        base = [dict(kp=kp, kd=round(kp * r, 5), ki=ki, il=il, hy=hy, ez=np.inf) for kp, r, ki, il, hy in itertools.product(*G2.values())]
        for axis in AX:
            res = search([dict(c, B=B) for c in base for B in B2[axis]], axis, full=True, seeds=(1, 2, 3))
            json.dump(res, open(f'stage2_{axis}.json', 'w'), default=float)
            print(axis, 'configurazioni', len(res), 'passano tutte', sum(r['pass_frac'] == 1 for r in res))
