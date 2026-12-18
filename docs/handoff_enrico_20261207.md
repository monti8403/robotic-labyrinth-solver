# Handover Dati Reali per Ricalcolo MATLAB (`state_model`) — 2026-12-07

> **Da:** Lorenzo Montineri (`exp/2026-12-02-paper-maze-e2e`)  
> **Per:** Enrico Ganora (`exp/2026-12-06-pid-sizing` → `hardware/simulation/state_model/`)  
> **Obiettivo:** Aggiornare `passo1..passo4` con tutte le **misure reali su banco del 07/12/2026** e ricalcolare i guadagni PID + compensazione backlash per M3/M4 sulla nuova pallina piena in polistirolo.

---

## 1. File CSV archiviati in `docs/bench_data/` (tracciati su Git)

Tutti i file grezzi della sessione sono stati copiati da `logs/` (gitignored) a `docs/bench_data/`:

1. **[`step_latency_20261207_163813.csv`](./bench_data/step_latency_20261207_163813.csv)** (`tools/test_step_latency.py`, `COM7` + `Camera 1`, senza pallina, step `±3.0°`, `36/40` prove valide, `0` invalide, `4` timeout):
   - **Totale complessivo (`N=36`):** mediana **`109.0 ms`**, media **`118.3 ms`**, std `63.0 ms`, min `63.3 ms`, p95 `195.8 ms`, max `431.6 ms`.
   - `roll / up` (`N=9`, 1 miss): mediana `104.8 ms`, media `101.2 ms`, min `76.9 ms`, max `121.9 ms`.
   - `roll / down` (`N=8`, 2 miss): mediana `133.0 ms`, media `137.1 ms`, min `100.4 ms`, max `189.9 ms`.
   - `pitch / up` (`N=9`, 1 miss): mediana `82.2 ms`, media `130.3 ms` (1 outlier `431.6 ms`), min `64.3 ms`.
   - `pitch / down` (`N=10`, 0 miss): mediana `99.9 ms`, media `107.9 ms`, min `63.3 ms`, max `213.5 ms`.
2. **[`stiction_ramp_20261207.csv`](./bench_data/stiction_ramp_20261207.csv)** (rampa automatica `0.1°` senza carico, `cv2.phaseCorrelate`, compensazione OFF):
   - **Roll (`+0.5° → +4.0° → +0.5°`):** banda morta all'inversione **`~3.1°`** (`+4.0° → +0.9°` fermo, poi salto `1.57 px` a `+0.6°`; in salita salto max `2.43 px` a `+3.7°`).
   - **Pitch (`-2.5° → +1.0° → -2.5°`):** banda morta all'inversione **`~2.6–2.9°`** (`+1.0° → -1.9°` fermo), con salti stick-slip di **`~0.3–0.6°`** su entrambi gli assi.
   - *Causa fisica verificata sul banco:* gioco meccanico nei braccetti servo↔piano + alimentatore a `5.5 V / 1.5 A` max.
3. **[`stiction_ramp_compensated_20261207.csv`](./bench_data/stiction_ramp_compensated_20261207.csv)** (stessa rampa `0.1°` con `BacklashCompensator` attivo):
   - Con `backlash_roll_deg = 2.0°`, `backlash_pitch_deg = 1.8°`, `backlash_hysteresis_deg = 0.15°`: zero sovra-compensazione/chatter; banda morta all'inversione scesa a **`1.3°` su roll (`-58%`)** e **`0.8°` su pitch (`-70%`)**.
4. **[`closedloop_enrico_20261207_171330.csv`](./bench_data/closedloop_enrico_20261207_171330.csv)** — **Run M3 #1 (STABILE, si ferma fuori centro):**
   - Setup: foglio di carta attuale (`208×197 mm`, trim `+2.0° / -0.9°`), **nuova pallina nera piena in polistirolo**, `--open-plate`, target `(104.0, 98.5) mm`.
   - Controllo: `kp = 0.035, ki = 0.0, kd = 0.0275`, `BacklashCompensator` (`roll = 1.2°, pitch = 1.0°, hyst = 0.40°`), fix hold durante micro-dropout (`<= 500 ms`), `ball_hsv.v_high = 105`, `min_circularity = 0.30`.
   - Risultato (`N=2,243`, `110.3 s`): `ball_found = 85.9%` (`1,926/2,243`), pallina **stabilizzata** con rumore `±0.16 mm` a `(125.1, 133.1) mm` (errore stazionario `21.1 mm` in X, `34.6 mm` in Y) con comando fermo a `(+0.80°, -0.15°)` (dentro la banda morta residua, perché `ki = 0`).
5. **[`closedloop_enrico_20261207_172313.csv`](./bench_data/closedloop_enrico_20261207_172313.csv)** — **Run M3 #2 (INSTABILE / OSCILLATORIO):**
   - Controllo: `kp = 0.050, ki = 0.006, kd = 0.038, integral_limit = 200.0`, `BacklashCompensator` (`roll = 1.6°, pitch = 1.4°, hyst = 0.35°`).
   - Risultato (`N=837`, `41.5 s`): `ball_found = 87.8%` (`735/837`), entra in oscillazione sostenuta su tutta la tavola (`x=[25.7..165.7] mm`, `y=[42.1..177.1] mm`), saturando fino a `±6.0°` con continui scatti di backlash (`145` roll, `239` pitch `>1°`).

---

## 2. Parametri aggiornati da inserire in `passo1`, `passo3`, `passo4`

| Parametro MATLAB | Valore precedente (`06/12`) | **Nuovo valore reale (`07/12`)** | Fonte |
| :--- | :--- | :--- | :--- |
| `cJ` (pallina) | `2/3` (`Kg = 102.7`) | **`2/5` (`Kg = 122.3 mm/s²/deg`, `+19%`)** | Pallina piena in polistirolo |
| `T` (frame period) | `0.048 s` | **`0.049 s`** (`48.7–49.2 ms`, `20.5 FPS`) | `test_log.md` Session 4 & M3 CSV |
| `tPc` (`t_frame_to_cmd_ms`) | `0.0045 s` (stimato) | **`0.0048 s`** (steady) / **`0.0091 s`** (con UI) | `ThreadedCamera` Session 4 & M3 CSV |
| `Lcam` (ottica+USB+display) | `0.061 s` (calibrato) | **`0.0634 s`** (con display → `~0.050–0.055 s` pura) | `measure_cam_latency.py` (`N=1`) |
| `L` totale (cmd → frame) | `0.121 s` (1 step 02/12) | **Mediana `0.109 s`** (media `0.118 s`) + `tPc` (`~0.114–0.127 s`) | `step_latency_20261207_163813.csv` (`36/40`) |
| Banda morta inversione (`b`+attrito) | `b = 2°`, `dsRoll = 2.6°` | **Senza comp:** `~3.1°` roll, `~2.7°` pitch. **Con comp (`1.2/1.0°`):** residuo `~1.8–2.1°` (a `2.0/1.8°`: `1.3° / 0.8°`) | `stiction_ramp_*.csv` |
| Compensatore in codice | Non ancora in `src/` | **Già in `src/control.py:BacklashCompensator`** (picco/valle con `backlash_hysteresis_deg`) | Config: `backlash_roll_deg`, `backlash_pitch_deg`, `backlash_hysteresis_deg` |
| Esposizione camera | Da provare manuale `-5/-6` | **Bloccata dal driver `CAP_DSHOW`** (`-1.0 / -4.0` ignorato) | Session 4 driver check |
| Shift omografia statica `H` | Stimato `~4 mm` roll / `~8 mm` pitch | **Misurato a `±6°`:** `1.4 mm` roll `+6°`, **`11.2 mm` media (`13.9 mm` max)** pitch `+6°` | Check `H0` Session 4 |

### Nota compatibilità lettura nuovi CSV in MATLAB (`passo4_nonlineare.m`)
Nei CSV di oggi sono state aggiunte 3 colonne (`t_queue_ms`, `t_proc_ms`, `t_frame_to_cmd_ms`). `readtable` di MATLAB le legge senza problemi; inoltre le formule già presenti in `passo4_nonlineare.m`:
- `D.t_s + D.t_capture_ms/1000` continua a dare esattamente `captured.t_end` (istante di arrivo frame in RAM),
- `D.t_s + D.t_total_pc_ms/1000` continua a dare esattamente l'istante di scrittura seriale del comando (`t6`).

---

## 3. Cosa chiediamo al ricalcolo MATLAB (`e0r3` aggiornato)
1. **Validare `passo1..passo4` con `Kg = 122.3`**, ritardo reale (`L ≈ 114–127 ms`), e riprodurre entrambi i run di oggi (**`171330` stabile fuori centro** e **`172313` oscillatorio**).
2. **Trovare il compromesso ottimale `(kp, ki, kd, integral_limit, backlash_roll_deg, backlash_pitch_deg, backlash_hysteresis_deg)`** che porti la pallina piena in polistirolo al centro (`±5–8 mm`) **senza** innescare il ciclo limite visto in `172313` (ad esempio testando in simulazione `kp ≈ 0.030–0.038`, `ki` piccolo `0.002–0.004`, `integral_limit` intermedio `50–100`, e `backlash_roll/pitch ≈ 1.8–2.0° / 1.5–1.8°` con `hyst = 0.30–0.40°`, oppure limitando l'azione integrale dentro `±25 mm` dal target).
