"""Simulatore vettorizzato di un asse del labirinto (pallina piena 20 mm), N casi in parallelo.

Catena: PID di control.py (integrale mm*s limitato, integrazione condizionata, -kd*v_filt, clamp +-6)
-> BacklashCompensator peak/valley (esatto) -> clamp assoluto (trim) -> ritardo Lact
-> servo (velocita' max w, attrito: parte a dsOn, si ferma a dsOff) -> gioco b -> pallina x'' = Kg*(piano - errore trim)
-> ritardo Lcam -> camera a T con rumore e buchi (hold del comando, reset del filtro al riaggancio) -> filtro EMA di vision.py.
Unita': mm, gradi di piano, s. Tutti i parametri sono array (N,) o scalari.
"""
import numpy as np

KG = 9810 * 5 / 7 * np.pi / 180          # 122,3 mm/s^2 per grado, pallina piena (J = 2/5 m r^2)
T = 0.049                                # periodo dei frame (CSV 07/12: 48,9 ms medio)
SUB = 12                                 # passi di fisica per frame
DT = T / SUB                             # 4,08 ms
FC = 4.5                                 # lpf_cutoff_hz (config)
ALPHA = (2 * np.pi * FC * T) / (1 + 2 * np.pi * FC * T)
W_SERVO = 282 * 0.2                      # 56,4 gradi/s di piano (passo 4)
TAU_S = 0.010
DS_OFF = 0.018
LACT = 0.020                             # PC 7,6-8 ms (CSV 07/12) + meta' ACK 2,3 + attesa PWM 10
LCAM_NOM = 0.061                         # passo 4, tarato: ritardo d'anello ~121 ms
DROP_LEN = np.array([1, 1, 1, 2, 2, 2, 3, 3, 3, 4, 1, 2, 2, 6])   # buchi <= 6 frame (CSV 07/12)
DROP_P = 0.006                           # inizio di un buco per frame (12/1950 e 5/837 nei CSV)


def simulate(p, t_end=35.0, t_win=15.0, seed=0, drop=True, long_drops=False, trace=None):
    """p: dict di array (N,): kp ki kd il hy ez B (comp) b ds trim_err L x0 side lo hi.
    Ritorna metriche sulla finestra finale e sull'intera corsa."""
    rng = np.random.default_rng(seed)
    N = max(np.size(v) for v in p.values())
    g = {k: np.broadcast_to(np.asarray(v, float), (N,)).copy() for k, v in p.items()}
    n_act = int(round(LACT / DT))
    n_cam = np.round((LCAM_NOM + g['L'] - 0.121) / DT).astype(int)
    HB = int(n_cam.max()) + 2
    xb = np.tile(g["x0"], (HB, 1))               # storia della posizione per il ritardo della camera
    x = g['x0'].copy(); v = np.zeros(N)
    s = np.zeros(N); pl = g['side'] * g['b'] / 2  # servo al livello, piano appoggiato su un lato del gioco
    act = np.zeros(N, bool)
    cmd = np.zeros(N); pend = np.zeros(N)        # comando al servo e comando in arrivo (dopo Lact)
    I = np.zeros(N); fpos = np.zeros(N); prev_found = np.zeros(N, bool)
    cdir = np.zeros(N); anc = np.zeros(N); anc_set = np.zeros(N, bool)
    last_cmd = np.zeros(N); drop_left = np.zeros(N, int); lost_t = np.zeros(N)
    lost = np.zeros(N, bool)
    emax = np.full(N, -np.inf); emin = np.full(N, np.inf); esum = np.zeros(N); nwin = 0; nsat = np.zeros(N)
    t_in = np.full(N, np.nan)                    # ultimo istante fuori da +-8 mm (assestamento)
    ar = np.arange(N)
    nsteps = int(round(t_end / DT))
    k_apply = -1
    for k in range(nsteps):
        t = k * DT
        if k % SUB == 0:                         # ---- frame: camera + controllo
            xm = xb[(k - n_cam) % HB, ar] + rng.normal(0, 0.15, N)
            if drop:
                start = (drop_left == 0) & (rng.random(N) < DROP_P)
                lens = rng.choice(np.array([12, 16, 29]) if long_drops else DROP_LEN, N)
                drop_left = np.where(start, lens, drop_left)
            found = drop_left == 0
            drop_left = np.maximum(drop_left - 1, 0)
            lost_t = np.where(found, 0.0, lost_t + T)
            # filtro (step_ball_filter): reset al riaggancio, v = 0 sul primo frame
            reset = found & ~prev_found
            fnew = np.where(reset, xm, ALPHA * xm + (1 - ALPHA) * fpos)
            vf = np.where(reset, 0.0, (fnew - fpos) / T)
            fpos = np.where(found, fnew, fpos)
            # PID (control.py), riferimento 0
            e = -fpos
            pint = np.clip(I + e * T, -g['il'], g['il'])
            pint = np.where(np.abs(e) < g['ez'], pint, I)          # opzione: integra solo vicino al target
            uu = g['kp'] * e + g['ki'] * pint - g['kd'] * vf
            ok = (np.abs(uu) <= 6) | ((uu > 6) & (e < 0)) | ((uu < -6) & (e > 0))
            Inew = np.where(ok, pint, I)
            u = np.clip(g['kp'] * e + g['ki'] * Inew - g['kd'] * vf, -6, 6)
            # BacklashCompensator.apply (esatto, invariante per traslazione del trim)
            first = ~anc_set
            d0 = (cdir == 0) & ~first
            dl = u - anc
            up0 = d0 & (dl >= g['hy'] - 1e-12); dn0 = d0 & (dl <= -g['hy'] + 1e-12)
            pos = (cdir > 0) & ~first; neg = (cdir < 0) & ~first
            pos_new = pos & (u > anc); pos_rev = pos & ~(u > anc) & (u <= anc - g['hy'] + 1e-12)
            neg_new = neg & (u < anc); neg_rev = neg & ~(u < anc) & (u >= anc + g['hy'] - 1e-12)
            ndir = np.where(up0 | neg_rev, 1.0, np.where(dn0 | pos_rev, -1.0, cdir))
            nanc = np.where(first | up0 | dn0 | pos_new | pos_rev | neg_new | neg_rev, u, anc)
            c = np.clip(u + 0.5 * g['B'] * ndir * ~first, g['lo'], g['hi'])
            # applica solo con pallina trovata, altrimenti hold (main.py); failsafe oltre 500 ms
            upd = found & ~lost
            I = np.where(upd, Inew, I)
            cdir = np.where(upd, ndir, cdir); anc = np.where(upd, nanc, anc)
            anc_set = anc_set | upd
            last_cmd = np.where(upd, c, last_cmd)
            fs = lost_t > 0.5
            if fs.any():                            # failsafe: reset PID, filtro e compensatore, piano al trim
                I[fs] = 0; cdir[fs] = 0; anc_set[fs] = False; last_cmd[fs] = 0
            prev_found = found & ~fs
            pend = last_cmd.copy(); k_apply = k + n_act
            if t >= t_end - t_win:
                emax = np.maximum(emax, x); emin = np.minimum(emin, x); esum += np.abs(x); nwin += 1
                nsat += np.abs(u) >= 5.999
            if trace is not None:
                trace.append((t, x.copy(), u.copy(), c.copy(), pl.copy(), found.copy()))
        if k == k_apply:
            cmd = pend
        # ---- fisica
        err = cmd - s
        act = np.where(np.abs(err) > g['ds'], True, np.where(np.abs(err) < DS_OFF, False, act))
        s = s + act * np.clip(err / TAU_S, -W_SERVO, W_SERVO) * DT
        pl = np.clip(pl, s - g['b'] / 2, s + g['b'] / 2)
        a = KG * (pl - g['trim_err'])
        v = np.where(lost, 0, v + a * DT); x = np.where(lost, x, x + v * DT)
        lost |= np.abs(x) > 100
        out8 = np.abs(x) > 8
        t_in = np.where(out8, t, t_in)
        xb[k % HB] = x
    return dict(max_abs=np.maximum(np.abs(emax), np.abs(emin)), p2p=emax - emin, mean_abs=esum / max(nwin, 1),
                sat=nsat / max(nwin, 1), lost=lost, t_settle=t_in + DT, final=x)


def passes(m, emax=8.0, p2p=5.0, emean=5.0, sat=0.05):
    return (~m['lost']) & (m['max_abs'] <= emax) & (m['p2p'] <= p2p) & (m['mean_abs'] <= emean) & (m['sat'] <= sat)


if __name__ == '__main__':
    # autoverifica: senza gioco, attrito, rumore e buchi il PID nominale porta la pallina a 0
    base = dict(kp=0.0294, ki=0.0028, kd=0.0231, il=25, hy=0.4, ez=np.inf, B=0, b=0.0, ds=0.0,
                trim_err=0, L=0.121, x0=-30, side=0, lo=-6, hi=6)
    m = simulate(base, t_end=20, t_win=5, drop=False)
    assert m['max_abs'][0] < 2.5, m
    # gioco 2 gradi senza compensazione: zona morta, la pallina resta lontana
    m2 = simulate({**base, 'b': 2.0}, t_end=20, t_win=5, drop=False)
    assert m2['max_abs'][0] > 5, m2
    print('autoverifica ok', m['max_abs'][0], m2['max_abs'][0])
