# Analisi indipendente dati banco 07/12/2026 (verifica numeri handoff Lorenzo)

Script `a*.py`, `common.py`, `recon.py` in questa cartella (Python 3.10 + numpy/scipy, nessuna modifica ai file sorgente).
Stato: **COMPLETO (punti 1-5)**. Sintesi parametri per il modello in sezione 6, discrepanze con l'handoff in sezione 7.

**ALERT 1 (cambia il significato dei dati):** in entrambe le corse il PWM e' stato spento prima della fine del file. Corsa #1: controllo reale solo t = 7.06-70.67 s (63.6 s, di cui la pallina c'e' da 11.8 s); gli ultimi **39.3 s sono PWM spento** (nessuna scrittura seriale, ACK -1): la "tenuta stabile a (125.1,133.1) con comando fermo (0.80,-0.15)" non e' in anello chiuso. Corsa #2: controllo reale t = 6.59-36.91 s (30.3 s). Usare la colonna `pwm_active` dei CSV ridotti. Dettagli in 3.0.
**ALERT 2:** il ritardo d'anello del test (114 ms) contiene mezzo periodo di campionamento (+24.5 ms) per la fase casuale tra comando e frame: vedi 1.4 prima di inserirlo in un modello gia' campionato a ZOH.

Convenzioni di lettura: "OK" = il numero di Lorenzo torna; **NON TORNA** = discrepanza.

---

## 1. Latenza

### 1.1 Cosa e' stato verificato sul file `step_latency_20261207_163813.csv`

- 40 prove, 0 invalide (`valid=1` per tutte), 36 rilevate, **4 timeout = prove 4, 5, 16, 38**. OK con handoff.
- Statistiche complessive (N=36): mediana 109.0, media 118.3, std 63.0, min 63.3, p90 151.7, p95 195.8, max 431.6 ms. OK (p95 con interpolazione lineare di numpy; stesso metodo del test).
- Per gruppo: N, miss, mediana, media, min, max, p95 di `test_log.md` e handoff tornano tutti (roll/up 104.8/101.2, roll/down 133.0/137.1, pitch/up 82.2/130.3, pitch/down 99.9/107.9).
- Outlier (regola 1.5 IQR, sul totale): 213.5 (prova 12, pitch/down) e 431.6 ms (prova 17, pitch/up).
- Il ritardo e' quantizzato dal periodo frame: `frames_after_cmd` = 3 -> 63-88 ms, 4 -> 100-141 ms, 5 -> 162-190 ms, 6 -> 213 ms, 10 -> 432 ms. Il frame "colpito" e' il (frames_after-1)-esimo dopo il comando (serve una conferma su 2 frame consecutivi), quindi `delay = U + (m-1)*T` con U fase casuale in [0,T).

### 1.2 Risultato chiave: i timeout e gli outlier sono TUTTI inversioni di moto (gioco), non latenza

Ricostruito dal codice (`test_step_latency.py`): ogni prova tiene il trim 1-2 s (l'asse torna al trim dopo il gradino precedente), poi fa lo step ±3° su UN asse. Quindi per un asse, **la prova e' un'inversione rispetto all'ultimo moto di quell'asse se ha la stessa direzione della prova precedente sullo stesso asse** (up dopo up, down dopo down: l'asse stava tornando al trim in verso opposto).

| classe | prove | timeout | rilevate | mediana delay | note |
|---|---|---|---|---|---|
| nessuna inversione (o prima prova dell'asse) | 35 | 1 (prova 16) | 34 | 106.2 ms | `peak_score` 20-42 (movimento netto) |
| **inversione** (stesso verso della prova precedente sullo stesso asse) | 5 (prove 4, 5, 12, 17, 38) | **3** (4, 5, 38) | 2 (213.5 e 431.6 ms) | - | `peak_score` 6.6-9.9 contro soglia 7.7-10.5: **il piano quasi non si muove** |

Interpretazione (coerente con la banda morta 3.0-3.4 deg misurata alle rampe): uno step di 3.0 deg dopo un'inversione cade DENTRO il gioco+attrito (3.3 deg roll, 3.0-3.1 deg pitch) e il ROI del test non vede quasi nulla. 3 timeout su 5 e 2 rilevazioni "al limite" (peak/soglia 1.19 e 1.04) sono questo effetto. L'unico timeout non da inversione e' la prova 16 (roll/down): `peak_score` 30.3 contro soglia 30.29, soglia gonfiata dal rumore di fondo (`noise_std` 3.58, il piu' alto della sessione) = quasi-colpito, artefatto di soglia, non mancato movimento.

**Conseguenza per il modello:** le statistiche "complessive" di Lorenzo (mediana 109, p95 195.8, max 431.6) mescolano il ritardo vero (servo+camera) con 2 casi di gioco non catturato bene. Il ritardo da usare e' quello delle prove senza inversione. Il test **non misura** il tempo di attraversamento del gioco: lo step e' troppo piccolo per quello.

### 1.3 Statistiche per asse/verso (ms, `delay_ms` = comando scritto -> arrivo primo frame col piano in moto)

Tutte le prove rilevate (come nell'handoff) e, sotto, senza le 2 prove con inversione.

| gruppo | N | mediana | media | p90 | p95 | min | max |
|---|---|---|---|---|---|---|---|
| ALL | 36 | 109.0 | 118.3 | 151.7 | 195.8 | 63.3 | 431.6 |
| roll | 17 | 114.9 | 118.1 | 149.6 | 167.4 | 76.9 | 189.9 |
| roll/up | 9 | 104.8 | 101.2 | 116.9 | 119.4 | 76.9 | 121.9 |
| roll/down | 8 | 133.0 | 137.1 | 170.2 | 180.1 | 100.4 | 189.9 |
| pitch | 19 | 88.3 | 118.5 | 148.3 | 235.3 | 63.3 | 431.6 |
| pitch/up | 9 | 82.2 | 130.3 | 191.7 | 311.7 | 64.3 | 431.6 |
| pitch/down | 10 | 99.9 | 107.9 | 140.1 | 176.8 | 63.3 | 213.5 |
| **senza inversione** ALL | 34 | **106.2** | **106.3** | 135.3 | **148.6** | 63.3 | 189.9 |
| senza inv. roll | 17 | 114.9 | 118.1 | 149.6 | 167.4 | 76.9 | 189.9 |
| senza inv. roll/up | 9 | 104.8 | 101.2 | 116.9 | 119.4 | 76.9 | 121.9 |
| senza inv. roll/down | 8 | 133.0 | 137.1 | 170.2 | 180.1 | 100.4 | 189.9 |
| senza inv. pitch | 17 | 82.5 | 94.5 | 127.5 | 131.8 | 63.3 | 131.9 |
| senza inv. pitch/up | 8 | 81.4 | 92.7 | 124.5 | 128.1 | 64.3 | 131.7 |
| senza inv. pitch/down | 9 | 88.3 | 96.2 | 126.2 | 129.1 | 63.3 | 131.9 |

(per roll l'inversione non ha prodotto alcuna rilevazione: gli stati roll sono gia' tutti "senza inversione".)

Asimmetrie:
- **Roll up vs down: reale** (mediana 104.8 vs 133.0, Mann-Whitney p = 0.008, N = 9 vs 8). Non e' spiegata dal gioco (nessuna di queste prove e' un'inversione). Cause plausibili non separabili con questi dati: soglia/ROI (il gradino in un verso sposta il bordo "dentro" il ROI, nell'altro "fuori"), o carico/gravita' del servo. Per il modello: usare il ritardo roll pesato 50/50 oppure l'asse peggiore (conservativo).
- **Pitch up vs down: non significativa** (82-88 ms, p = 0.67).
- **Roll vs pitch**: roll piu' lento di ~25-30 ms (mediana 115 vs 82.5). Stessa osservazione: ROI/geometria, non gioco.
- **La domanda "asimmetria su/giu' compatibile con il gioco?"**: NO per il roll (le prove non sono inversioni). Il gioco spiega solo gli outlier lunghi del pitch (213 e 432 ms) e i timeout.

### 1.4 Ritardo d'anello

Definizione richiesta: ritardo del test + tempo PC frame->comando. Dalle due corse closed-loop (`t_frame_to_cmd_ms`):
- Corsa #1 (171330): media 7.69, mediana 7.72, p95 11.29 ms. Corsa #2 (172313): media 8.09, mediana 8.21, p95 11.68 ms.
- **NON TORNA con l'handoff**: `tPc = 0.0048 s (steady) / 0.0091 s (con UI)`. Nei due run reali 07/12 il valore e' ~**7.7-8.1 ms** (4.8 ms e' la misura "camera-only" di Session 4; 9.05 ms e' di un'altra corsa, 170255). Il motivo e' `t_queue_ms` = 4.3 ms (polling Tk ogni 8 ms in `main.py`), contro 0.78 della misura isolata. Uso 7.8 ms.

| ritardo d'anello = delay_test + 7.8 ms | mediana | media | p95 |
|---|---|---|---|
| ALL, tutte le rilevate | 117 | 126 | 204 |
| ALL, senza inversione (**consigliato**) | **114** | **114** | **156** |
| roll up / roll down | 113 / 141 | 109 / 145 | 127 / 188 |
| pitch up / pitch down (senza inv.) | 89 / 96 | 100 / 104 | 136 / 137 |
| roll (tutto) | 123 | 126 | 175 |
| pitch (senza inv.) | 90 | 102 | 140 |

L'handoff dice `L ~ 114-127 ms` (mediana+4.8 ... media+9.1): comprende 126 della media "sporca"; per le prove senza inversione 114 e' sia mediana che media.

**ATTENZIONE per il modello, bias di quantizzazione (non e' un errore di Lorenzo, ma va deciso):** il test misura l'arrivo del primo frame che mostra il moto; la fase tra comando e istante di esposizione e' casuale, quindi `delay_test` = (servo + camera) + U con U ~ uniform(0, T), media T/2 = 24.5 ms. Se nel modello a tempo discreto il campionamento a T e il mantenimento a gradino (ZOH) sono gia' modellati esplicitamente, il ritardo puro continuo da inserire e' ~**delay_test - T/2 + tPc**: mediana 106.2 - 24.5 + 7.8 = **~90 ms** (media ~90, p95 ~132 conservando la fase), cioe' ~24 ms meno del 114 ms "grezzo". Usare 114 in un modello gia' campionato+ZOH conta due volte mezzo periodo. Inoltre `t_frame_to_cmd` contiene gia' parte del T/2 lato PC (il comando e' scritto 8 ms dopo l'arrivo frame, quindi il comando sta fermo per T=49 ms in ZOH).
Scomposizione: `delay_test - T/2` (media senza inversione) = 106.3 - 24.5 = ~82 ms = latenza camera esposizione->arrivo (~50-55 ms, Session 4, `measure_cam_latency`, N=1) + servo/PWM/meccanica fino al moto visibile: ~**27-32 ms** (stima, incertezza +-15 ms perche' la camera e' misurata con una sola prova e il ROI introduce un ritardo di soglia).

### 1.5 Periodo frame nelle corse (`dt_ms`, escluso il primo frame di avvio)

| corsa | N | media | mediana | p90 | p95 | max |
|---|---|---|---|---|---|---|
| #1 171330 | 2242 | 48.90 | 48.02 | 48.59 | 63.54 | 65.31 |
| #2 172313 | 836 | 48.90 | 48.02 | 48.59 | 63.55 | 64.67 |

- OK con handoff: T = 48.9 ms (20.45 FPS). **Ma la distribuzione NON e' gaussiana**: il periodo e' quantizzato a multipli di 16 ms (granularita' timer Windows): **94.4% dei frame a 48.0 ms, 5.6% a 64.0 ms** (126/2242 e 47/836), nessun valore intermedio sostanziale. Per il modello: T nominale = 48.0 ms (20.83 Hz) con ~5.6% di periodi a 64 ms (media 48.9). Il PID usa il `dt` reale, quindi gli integrali/derivate vedono questi salti.
- `t_capture_ms` = `dt_ms` entro 0.06 ms (`t_start` del frame k = `t_end` del frame k-1).
- Nessun frame saltato (|t_end[k] - t_start[k+1]| < 0.12 ms).
- Verificate le formule di export: `t_s + t_capture_ms/1000` = istante di arrivo del frame in RAM (`captured.t_end`); `t_s + t_total_pc_ms/1000` = istante `t6` di scrittura seriale (`t_total_pc = t6 - captured.t_start`; `t_total_pc - t_capture - t_frame_to_cmd` < 0.001 ms). Coerenti con `main.py`.

---

## 2. Rampe (stiction/backlash)

Script `a2_ramp.py`. I CSV delle rampe NON hanno timestamp (solo indice): velocita' della rampa e dinamica non ricavabili. Spostamento "principale": roll = `dy_px`, pitch = `dx_px` (l'altro canale e' ~0 salvo la deriva incrociata di ~2.8 px nella discesa pitch compensata).

### 2.1 Conversione px -> gradi (assunzioni esplicite)

Non esiste una calibrazione px/deg nei file. Metodo: quando il piano e' "agganciato" (fuori dal gioco) segue il comando 1:1, quindi la pendenza di spostamento_px vs angolo_comandato nei tratti agganciati e' la scala px/deg. Regressione sui tratti agganciati:

| tratto | roll px/deg | pitch px/deg |
|---|---|---|
| compensata, salita | 2.07 (estremi 2.33) | 3.73 (estremi 4.16) |
| compensata, discesa | 2.09 (estremi 2.55) | 3.13 (estremi 3.37) |
| non comp., salita | 3.28 (distorta: aggancio in ritardo + "recupero" a salti) | 3.86 |

Scala adottata: **roll 2.1 px/deg (range 2.1-2.5), pitch 3.4 px/deg (range 3.1-3.9)**. Incertezza ~±20-25% su tutte le ampiezze in gradi dei salti; le **bande morte in gradi NON dipendono dalla scala** (sono differenze di angolo comandato). Il solo controllo indipendente disponibile e' che salita e discesa compensate danno la stessa pendenza (2.07/2.09 roll), e che a cmd=4.0 le due rampe roll danno lo stesso spostamento (5.05 vs 5.26 px). Il rapporto roll/pitch (0.6) non e' confrontabile con il check statico di omografia H0 (marker ai bordi, geometria diversa).

### 2.2 Banda morta all'inversione (gradi di angolo comandato)

| caso | picco inversione | ultimo comando "fermo" | primo moto (soglia 0.35-0.75 px) | banda "fermo" | banda "onset" | dichiarato da Lorenzo |
|---|---|---|---|---|---|---|
| roll, senza comp | 4.0 | 0.9 | 0.8 (0.35 px) / 0.7 (0.75) / 0.6 (1.57 px) | **3.1** | **3.2-3.4** | 3.1 (**OK, estremo basso**) |
| pitch, senza comp | 1.0 | -1.9 | -2.0 (0.16 px) / -2.1 (0.74 px) | **2.9** | **3.0-3.1** | 2.6-2.9 (**OK, estremo alto; 2.6 non viene da questa rampa**) |
| roll, comp 2.0/hyst 0.15 (unita' des) | 4.0 | 2.8 | 2.7 (0.39 px) / 2.6 (1.06 px) | 1.2 | **1.3-1.4** | 1.3 (**OK**) |
| pitch, comp 1.8/hyst 0.15 (des) | 1.0 | 0.3 | 0.2 (2.1 px) | 0.7 | **0.8** | 0.8 (**OK**) |
| roll, comp, in unita' *sent* (angolo davvero inviato) | 5.0 | 1.8 | 1.7/1.6 | - | **3.3-3.4** | - |
| pitch, comp, in unita' *sent* | 1.9 | -0.6 | -0.7 | - | **2.6** | - |

Lettura:
- La banda fisica (angolo inviato dal PC tra picco e primo moto) e' **roll 3.3 deg riproducibile** in due rampe indipendenti (3.3 non comp. e 3.3-3.4 comp.). **Pitch 2.6-3.1 deg non riproducibile** (3.0-3.1 senza comp., 2.6 con comp.: ±0.3 deg di variabilita' stick-slip da una rampa all'altra; non e' una banda deterministica). Per il modello: gioco+attrito b ~ 3.3 deg (roll), ~2.8 ± 0.3 deg (pitch).
- In "des" la banda residua e' (banda_sent - backlash_comp + isteresi): roll 3.3 - 2.0 + 0.15 = 1.45 (misurato 1.3-1.4, torna); pitch 2.6-3.1 - 1.8 + 0.15 = 0.95-1.45 (misurato 0.8, basso estremo).
- **NON TORNA / non misurato**: l'handoff dice "con comp 1.2/1.0 residuo ~1.8-2.1 deg". Non esiste alcuna rampa con 1.2/1.0: e' un'estrapolazione, e ignora l'isteresi (0.40 nella corsa #1). Atteso in unita' des: roll 3.3 - 1.2 + 0.4 = **2.5**; pitch (2.6-3.1) - 1.0 + 0.4 = **2.0-2.5**. Il dato vero (2.0/1.8/0.15 -> 1.3/0.8) e' quello dichiarato correttamente.
- Banda morta in salita (da inizio rampa): non e' un'inversione (stato iniziale ignoto): roll onset a 2.4 (non comp.) vs 2.0 sent (comp.); pitch -0.5 vs +0.2 sent. Sono 0.4-0.7 deg di differenza solo per lo stato di partenza: conferma che la banda e' stocastica a livello ±0.5 deg.

### 2.3 Salti stick-slip (variazione di `step_jump_px` > 0.25 px entro il tratto agganciato)

| caso | n salti/passi | mediana px | max px | mediana deg | max deg | spaziatura mediana tra salti (deg cmd) |
|---|---|---|---|---|---|---|
| roll non comp., salita | 4/16 | 0.87 | 2.43 | **0.42** | 1.17 | 0.10 (media 0.23) |
| roll non comp., discesa | 2/2 | 0.99 | 1.57 | 0.48 | 0.75 | (tratto troppo corto) |
| pitch non comp., salita | 6/15 | 0.80 | 1.34 | **0.23** | 0.39 | 0.30 |
| pitch non comp., discesa | 2/5 | 0.65 | 0.74 | 0.19 | 0.22 | 0.30 |
| roll comp., salita | 11/30 | 0.59 | 0.90 | **0.29** | 0.43 | 0.10 (media 0.27) |
| roll comp., discesa | 6/22 | 0.90 | 1.09 | 0.43 | 0.53 | 0.20 (media 0.38) |
| pitch comp., salita | 11/17 | 0.70 | 1.46 | **0.20** | 0.42 | 0.10 (media 0.16) |
| pitch comp., discesa | 17/27 | 0.79 | 2.32 | 0.23 | 0.68 | 0.10 (media 0.15) |

(deg = px / scala 2.1 roll, 3.4 pitch; ±25%.)

- Confronto con "~0.3-0.6 deg su entrambi gli assi": **roll torna** (mediana 0.3-0.45, max 0.5-1.2). **Pitch NON torna**: mediana ~0.2 deg, max 0.4-0.7 (la loro cifra vale al piu' come massimo).
- La compensazione **non elimina** lo stick-slip, riduce solo i salti piu' grandi (roll non comp. max 1.17 deg -> comp. 0.43-0.53; mediana 0.42 -> 0.29-0.43). Stick-slip = comportamento di tipo Coulomb: il piano resta fermo finche' lo scarto angolare accumulato supera ~0.1-0.3 deg e poi recupera a salto di ~0.2-0.4 deg.
- Nota: nella discesa roll non compensata, `dy` oscilla 4.8/5.4 px su piano fermo (idx 52-67, `step_jump` fino a 0.65 px): e' errore di `phaseCorrelate` con spostamenti grandi (`resp` ~0.37), NON moto reale. Ho escluso quel tratto dai salti; incide su qualunque soglia < 0.7 px.

---

## 3. Corsa #1 (171330) -- kp 0.035, ki 0, kd 0.0275, comp 1.2/1.0, hyst 0.40

Script: `a3_run1.py`, `a3_map.py`, `a3b_rest.py`, `a3c_flips.py`, `a3d_noise.py`, `recon.py`.

### 3.0 FINDING CRITICO: il PWM e' stato spento a t = 70.72 s, gli ultimi 39.3 s NON sono controllati

Prova dai dati (stesso criterio nelle due corse): `t_uart_write_ms` e `uart_ack_rtt_ms`. Quando `pwm_active` e' vero `main.py` esegue `send_tilt` (scrittura ~0.28 ms, ACK -1 solo ~3% delle righe); quando e' falso non scrive (0.000 ms) e l'ACK resta -1.
- **Corsa #1: PWM attivo solo righe 138-1439 (t = 7.06 -> 70.67 s, 63.6 s). Dalla riga 1440 (t = 70.72 s) a fine file (110.3 s) PWM spento: 803 righe, 39.3 s, scrittura seriale = 0 e ACK = -1 in TUTTE.** Coincide con la riga in cui il compensatore si "azzera" (reset da `stop_pwm`: tasto `d`/SPAZIO chiama `pid.reset()`): il comando loggato passa da 1.39/-0.65 (comp attiva, +0.6/-0.5) a 0.79/-0.15 (= uscita PID pura). `main.py` continua a calcolare e loggare il PID con PWM spento, ma non lo invia.
- Corsa #2: PWM attivo righe 129-749 (t = 6.59 -> 36.91 s, 30.3 s); spento negli ultimi 4.3 s (stesso reset del compensatore alle righe 748-749).
- **Consequenza: la "prima tenuta stabile con rumore +-0.16 mm a (125.1, 133.1) con comando fermo (+0.80, -0.15)" del handoff / `test_log.md` NON e' una tenuta in anello chiuso.** Quel comando non e' mai stato inviato; la pallina e' ferma su un piano a servo disarmati (ultima posizione ~ (1.39, -0.65) +- gioco). L'unica parte controllata e ferma vicino a quel punto dura 2.3 s (t = 68.4-70.67, vedi 3.2).
- Le percentuali del handoff (ball_found 85.9% su 110.3 s; 87.8% su 41.5 s) sono su tutto il file, comprese le fasi a PWM spento (pallina non ancora sul piano o ferma a PWM spento).

Da confermare con Lorenzo/Enrico: hanno premuto `d`/SPAZIO a ~70.7 s (R1) e ~36.8 s (R2)? (probabile stop manuale a fine prova). Non cambia i dati, cambia il significato di "stabile".

### 3.1 Verifica mappatura assi e segni (dai dati, finestra PWM attiva)

Correlazione tra comando (relativo al trim, ritardato di L frame) e accelerazione della pallina (derivata seconda Savitzky-Golay 7/2 sulle posizioni raw):

| coppia | segno | picco di correlazione | pendenza |
|---|---|---|---|
| roll -> a_y | **positivo** | r = +0.69 a lag 5 frame (~240 ms) | +96 mm/s^2/deg |
| pitch -> a_x | **negativo** | r = -0.66 a lag 4 frame (~195 ms) | -98 mm/s^2/deg |
| roll -> a_x, pitch -> a_y | ~0 | |r| < 0.07 | trascurabile (disaccoppiamento OK) |

Corsa #2: roll -> a_y +143 (r +0.42, lag 2), pitch -> a_x -137 (r -0.45, lag 3); accoppiamento incrociato non trascurabile (roll -> a_x +139, r +0.33) perche' la traiettoria e' una grande orbita.
- **Mappatura confermata**: a_y = +k*(roll - roll0), a_x = -k*(pitch - pitch0), con roll = uy, pitch = -ux. Quindi a_x = +k*ux e a_y = +k*uy: nel modello per asse la pallina accelera nel verso di +u (u = kp*e - kd*v, e = target - pos) -> retroazione negativa corretta. (Il commento in `axes_to_tilt` "roll>0 -> -Y" vale per le flag non invertite; con invert_y = true e' il contrario.)
- Le pendenze 95-143 mm/s^2/deg sono ~ coerenti con Kg = 122.3 (5/7*9810*pi/180 = 122.30 mm/s^2/deg, **OK il calcolo di Lorenzo, 102.7 per la pallina cava e' 3/5*g**), ma NON sono una misura di Kg: sono pendenze comando-accelerazione attenuate da gioco, ritardo e anello chiuso (errori nelle variabili).
- Il picco a lag 4-5 frame (195-240 ms) include ritardo (~2-2.3 frame), filtro SG e dinamica del servo.

### 3.2 Parti ferme sotto controllo (PWM attivo)

| finestra | durata | posizione filtrata | errore (target - pos) | comando inviato (log) | relativo al trim (2.0, -0.9) | uscita PID pre-comp (ricostruita) | offset comp |
|---|---|---|---|---|---|---|---|
| A: 48.4-55.1 s | 6.7 s | (169.48, 112.56) | (-65.48, -14.06) mm | roll 2.108, pitch 0.891 | (+0.11, **+1.79**) | roll 1.508, pitch 1.392 | +0.60 / -0.50 |
| B: 68.4-70.67 s | 2.3 s | (125.47, 133.14) | (-21.47, -34.64) mm | roll 1.390, pitch -0.649 | (-0.61, +0.25) | roll 0.790, pitch -0.149 | +0.60 / -0.50 |
| (C: 70.7-109.5 s, PWM SPENTO) | 38.7 s | (124.98, 133.18) | (-20.98, -34.68) mm | non inviato (0.786, -0.166) | - | 0.786 / -0.166 | 0 (comp resettata) |

- Il handoff riporta errore (21.1, 34.6) e comando (+0.80, -0.15): numeri **corretti ma riferiti alla fase C (spenta)**. Sotto controllo, in B: (21.5, 34.6), cmd inviato (1.39, -0.65).
- Interessante per il modello: la pallina resta ferma con un'uscita PID **non nulla** (A: pitch +2.29 deg relativi al trim nell'uscita PID, +1.79 inviati) senza muoversi: zona di non-movimento pallina+piano (gioco 3.3/2.8 deg + attrito di rotolamento sulla carta). Il piano reale e' altrove (gioco): con comando inviato relativo al trim da -0.6 a +1.8 deg la pallina e' rimasta ferma in due punti diversi.
- Alla fine di A (t = 55.57 s) la pallina parte da sola (v_y -2, -8, -10, -17 mm/s con comando invariato): rottura dell'equilibrio, non causata da un cambio di comando (disturbo/vibrazione o creep del piano).

### 3.3 Rumore (finestre ferme)

| grandezza | A (controllata, 6.7 s) | B (controllata, 2.3 s) | C (PWM spento, 38.7 s) |
|---|---|---|---|
| rumore posizione RAW, std dopo detrend lineare (x, y) [mm] | 0.087, 0.040 | 0.034, 0.054 | 0.144, 0.065 |
| rumore "bianco" std(diff)/sqrt2 (x, y) [mm] | 0.061, 0.032 | 0.032, 0.060 | 0.052, 0.038 |
| ptp raw (x, y) [mm] | 0.88, 0.36 | 0.14, 0.25 | 0.96, 0.57 (con deriva lenta -0.25 mm) |
| velocita' filtrata vx, vy: std [mm/s] | 0.94, 0.51 | 0.45, 0.92 | 0.77, 0.54 |
| velocita' |v| p99 (vx, vy) [mm/s] | 4.0, 2.1 | 1.0, 2.3 | 2.7, 1.9 |

- Rumore posizione a pallina ferma: **sigma bianco ~0.03-0.06 mm** (dx e dy simili), +-0.16 del handoff = std con deriva lenta (C): OK come ordine di grandezza. Sotto controllo (servo attivi) non peggiora in modo visibile.
- **Rumore velocita' a riposo (filtro EMA 4.5 Hz, alpha ~0.58): sigma_v ~0.5-0.9 mm/s** (per asse; il filtro quasi non attenua la derivata: alpha alto a 20 Hz).
- Rumore del comando prima del compensatore a pallina ferma: sigma roll 0.014-0.026, pitch 0.013-0.027 deg (dominato da kd*v: 0.014-0.025; kp*e contribuisce solo 0.001-0.009 deg). **Dimensionamento isteresi: a riposo il rumore (6 sigma ~0.1-0.16 deg) e' 2.5-4x sotto 0.40.** Il rumore cresce con la velocita' (residuo dal liscio SG 7/2): lenta |v|<10: sigma 0.05-0.15 deg (p99 0.13-0.42); media 10-50: 0.13-0.16; veloce >50: 0.47-0.52 (p99 0.40-0.64, ma qui contiene dinamica vera, non solo rumore). Quindi 0.35-0.40 sono ~ il p99 del rumore in moto lento: chatter possibile in moto, assente a riposo.
- **Outlier di rilevazione** (frame isolato errato, la pallina "salta" di 15-60 mm e ritorna): 3 in R1 (t = 36.07, 38.66, 55.97 s) e 2 in R2 (7.08, 15.83 s). Quello a 55.97 s (136.0, 147.8) da' v = -395/+469 mm/s e fa partire il comando a -4.6/-6.0 poi +6.0/+5.6 per 2 frame (salti 10-11 deg: i massimi tra i salti a flip). Rarissimi (~1 ogni 20 s) ma da non ignorare nel modello se si simulano i salti di comando.

### 3.4 Pallina trovata e buchi (dropout), finestra PWM (dalla prima pallina vista: t = 11.76 s)

- `ball_found`: totale file 85.9% (1926/2243, OK); finestra PWM 86.2% (1122/1302); **da quando la pallina e' sul piano a fine finestra: 93.0%** (84 frame persi su 1206).
- Buchi (frame consecutivi con `ball_found = 0`, finestra PWM dopo la prima rilevazione): **15 buchi**, lunghezza in frame: 1:4, 2:3, 3:3, 4:1, 14:1, 15:1, 16:2 -> mediana 3, media 5.6, p90 16, max 16 frame. Durata del buco = (L+1)*T: mediana ~190 ms, media 320 ms, p90 810 ms, max 830 ms.
- Due classi nette: **11 buchi "corti" (1-4 frame, 50-250 ms)** = sfocatura da moto; **4 buchi "lunghi" (14-16 frame, 0.7-0.83 s, tutti a t = 12-13 s e 37-39 s)** = pallina fuori/occlusa, superano failsafe 500 ms -> comando neutro + reset PID/comp (+ reset LPF).
- Frequenza: ~0.25 buchi/s a pallina in moto; i buchi sono concentrati in fase transitoria (t < 14 s, 37-39 s).
- Failsafe nella finestra: 253 righe (19%), di cui la grande maggioranza e' **geofence** (pallina trovata ma oltre la zona sicura: x ~ 190-198 mm, t = 30.5-36.0 s, 113 righe consecutive con il comando = trim): non e' un dropout.
- Comportamento in codice verificato (ricostruzione esatta): in un dropout < 500 ms il comando e' **mantenuto all'ultimo valore finale (post-compensatore)**; alla riacquisizione il filtro LPF viene azzerato: prima posizione = raw, velocita' = 0.

### 3.5 Compensatore: ricostruzione dell'uscita PID e verifica contro `control.py`

Ricostruzione con `e = wp - (x_filt, y_filt)`, `u = kp*e - kd*v`, `roll = uy + 2.0`, `pitch = -ux - 0.9`, compensatore peak/valley (copia di `BacklashCompensator`), reset a failsafe/arm/stop, hold sui dropout:
- **Corsa #1: 1302/1302 righe di finestra PWM riprodotte entro 0.005 deg (solo arrotondamento al centesimo del CSV)** su roll e pitch. Corsa #2: 619/621 (le 2 eccezioni sono le righe 748-749 = reset da stop PWM).
- **OK**: il compensatore si comporta esattamente come in `control.py` (isteresi sul picco/valle, offset +-b/2). Particolarita' da replicare nel modello: (1) **dopo ogni reset (failsafe, arm, stop) `direction = 0` e NESSUN offset** finche' il comando non si e' mosso di >= hyst dal primo campione; (2) l'ancora segue il picco/valle (non e' un isteresi simmetrica sul valore corrente); (3) la direzione persiste anche quando il comando e' costante: la finestra A ha offset +0.60 (roll, dir +1) e -0.50 (pitch, dir -1) costante per 6.7 s.
- **Cambi di verso (flip) nella finestra PWM: roll 70, pitch 84** (1.1 e 1.3 al secondo; intervallo mediano 0.53 s roll / 0.40 s pitch, minimo 0.05 s = 1 frame). Ampiezza del salto del comando al flip: mediana 1.54 deg (roll), 1.40 deg (pitch) (= b + variazione del PID).
- Quando: flip per bin di 5 s (t = 10..70): roll 3, 7, 7, 14, 0, 4, 5, 6, 0, 10, 7, 7; pitch 2, 7, 7, 10, 1, 4, 9, 10, 0, 12, 11, 11. Nessuno nei bin 30-35 s (geofence/failsafe) e 50-55 s (pallina ferma, A): i flip avvengono solo mentre la pallina e' in moto. 8/9 attivazioni da direzione 0 e 7/8 reset in finestra (failsafe).
- **Salti del comando > 1 deg** (righe consecutive, escluse le righe con failsafe): roll 102, pitch 123. Di questi sono flip del compensatore 70 (roll) e 83 (pitch); gli altri 32/40 sono salti del PID (derivata, outlier di rilevazione).
- Riga per riga e' verificato anche il clamp +-6.0: saturazione `|cmd| >= 5.99` nel 1.3% (roll) e 0.2% (pitch) delle righe PWM.

---

## 4. Corsa #2 (172313) -- kp 0.050, ki 0.006, kd 0.038, integral_limit 200, comp 1.6/1.4, hyst 0.35

Script: `a4_run2.py`. Finestra PWM: righe 129-749 (6.59-36.91 s); transitorio iniziale + geofence/dropout fino a ~16 s; **blocco di controllo continuo e pulito: righe 341-747, t = 16.95-36.81 s (19.9 s), ball_found 100%, 0 righe failsafe**.

| grandezza | risultato (blocco 16.95-36.81 s) |
|---|---|
| range posizione filtrata | x [31.2, 165.7], y [43.4, 171.3] mm (target 104.0, 98.5). Il "x [25.7,165.7] y [42.1,177.1]" del handoff e' il range sull'intera finestra PWM senza failsafe (**OK**, include il transitorio iniziale) |
| **periodo** oscillazione | **~1.15-1.26 s** (x: FFT 0.79 Hz = 1.26 s, autocorr 1.15 s; roll cmd: 0.88 Hz = 1.14 s, autocorr 1.10 s; y: autocorr 1.06 s + componente lenta 0.06-0.23 Hz = deriva/orbita). Frequenza ~0.8-0.9 Hz |
| **ampiezza** | x: rms 24.0 mm (semi-ptp p5-p95 37 mm, ptp 134 mm); y: rms 19.6 mm (semi-ptp 30 mm, ptp 128 mm). Per terzi temporali (x): 26.3 -> 20.9 -> 23.8 mm: ampiezza sostenuta, non crescente ne' decrescente (**ciclo limite**) |
| ampiezza comando (rel. trim) | roll rms 2.82 deg (semi-ptp 4.49), pitch rms 4.01 deg (semi-ptp 5.90) |
| fase comando -> posizione | pitch -> x: posizione in ritardo di **~240 ms = -68 / -78 deg** a 0.79 Hz (correlazione max +0.85). roll -> y: fase tra +61 e +104 deg a 0.8-0.9 Hz (segnale y dominato da componente lenta: meno affidabile) |
| fase comando vs errore | il comando anticipa l'errore di **+78 deg** (pitch/x) a 0.79 Hz, +51 deg (roll/y a 0.23 Hz): effetto D |
| **saturazione +-6 deg (comando inviato)** | roll: 10.3% delle righe (>=5.5: 14.5%); pitch: 9.3% (>=5.5: 27.0%) |
| saturazione dell'uscita PID (prima di trim/comp) | |ux| >= 5.99: 18.7%, |uy| >= 5.99: 5.4% (ux, uy rms 3.94, 2.79 deg) |
| **integrale ricostruito** | Ix da -125.5 a +35.7, Iy da -51.1 a +28.9 mm*s; **massimo |I| = 126.8 (63% del limite 200): NON raggiunge mai integral_limit**. ki*I max 0.76 deg (x), 0.31 (y): trascurabile rispetto a P e D. Deriva lenta: Ix = +14 (t = 20 s) -> -42 (23) -> -84 (26) -> -104 (29) -> -122 (36.8 s) |
| compensatore | flip nel blocco: roll 33, pitch 40 (1.7 e 2.0 al secondo); ampiezza mediana del salto ai flip ~2.0 deg |
| salti > 1 deg | file intero: roll 153, pitch 246 (146/240 escludendo righe con failsafe, **OK con 145/239 del handoff entro +-1**). Ma solo 38 (roll) e 47 (pitch) coincidono con un flip del compensatore in finestra PWM: **~70% (88/161 su 126/208) sono salti dell'uscita PID**, non "continui scatti di backlash" |
| dropout | nel blocco 0 (100% found). In finestra PWM 3 buchi (1, 2 e 29 frame = 1.47 s a t = 14.4 s durante un episodio geofence); ball_found file 87.8% (735/837, **OK**), finestra PWM 94.8% |

Note:
- Il ciclo limite e' dominato da P, D e ritardo (+ clamp): l'integrale e' ancora lontano dal limite (max 63%) e contribuisce <0.8 deg; **integral_limit = 200 non e' la causa**, un limite piu' basso non cambierebbe l'oscillazione.
- A 0.8-0.9 Hz e ritardo d'anello ~114 ms (o ~90 ms continuo) la fase persa dal solo ritardo e' 33-37 deg (~26-30 deg col valore continuo): il resto del ritardo di fase (~-68/-78 deg totale tra comando e posizione) e' dinamica servo/gioco/filtro: utile come check di validazione del modello (deve riprodurre T ~1.15-1.26 s e semi-ampiezza ~37 mm in x).
- In R2 il blocco "0 failsafe" esclude i reset: il compensatore ha 0 reset per 19.9 s.

---

## 5. File ridotti per il modello

- `run1_171330_ridotto.csv` (2243 righe), `run2_172313_ridotto.csv` (837 righe). Script `a5_export.py`.
- Colonne: `t_s, t_cmd_s, t_frame_s, ball_found, x_raw_mm, y_raw_mm, wp_x_mm, wp_y_mm, roll_cmd_deg, pitch_cmd_deg` come richiesto, **piu' `pwm_active` (1 = servo davvero comandati, righe 138-1439 / 129-749) e `failsafe` (1 = comando neutro 2.0/-0.9 inviato)**. Usare `pwm_active = 1` per confrontare simulazione e dati.
- Formule dei tempi verificate su `main.py`: `t_cmd_s = t_s + t_total_pc_ms/1000` = istante `t6` (dopo `send_tilt`), nello stesso orologio `perf_counter` di `t_s` (`t_total_pc = t6 - captured.t_start`; `t_total_pc - t_capture - t_frame_to_cmd` < 0.001 ms su tutte le righe); `t_frame_s = t_s + t_capture_ms/1000` = istante di arrivo del frame in RAM (`captured.t_end`; `t_end[k] = t_start[k+1]` entro 0.115 ms, `dt_ms = t_capture_ms` entro 0.07 ms). **OK**. `t_cmd_s - t_frame_s` = `t_frame_to_cmd_ms` (mediana 7.7 / 8.2 ms nelle due corse).
- Avvertenze: (1) quando `ball_found = 0` x_raw/y_raw valgono 0.0 (non NaN), e `wp = -1.0` finche' non c'e' un piano; (2) l'esposizione fisica del frame avviene ~50-55 ms **prima** di `t_frame_s` (latenza camera); (3) `roll_cmd_deg`/`pitch_cmd_deg` sono quelli calcolati: se `pwm_active = 0` o `failsafe = 1` il comando realmente inviato e' (quando pwm attivo) il trim 2.0/-0.9; con `pwm_active = 0` non viene inviato nulla; (4) il comando e' scritto a `t_cmd_s` e tenuto fino alla scrittura successiva (ZOH ~48 ms, con il 5.6% di periodi a 64 ms).

---

## 6. Parametri per il modello (verificati)

| parametro | valore | note / fonte |
|---|---|---|
| Kg (non serve) | 122.3 mm/s^2/deg (5/7*9810*pi/180) | calcolo di Lorenzo OK; pendenza empirica comando-accelerazione 95-143, solo sanity check |
| Mappa segni | a_x = -k*(pitch - pitch0) = +k*ux ; a_y = +k*(roll - roll0) = +k*uy | verificato da correlazione (3.1) |
| T periodo frame | **48.0 ms (94.4% dei frame) + 64.0 ms (5.6%)**, media 48.90 ms (20.45 Hz), p95 63.5 | `dt_ms` di entrambe le corse (1.5) |
| tPc `t_frame_to_cmd` | **7.8 ms** (media 7.7 R1, 8.1 R2; p95 11.3-11.7) | NON 4.8 ms (handoff) |
| ritardo test cmd -> primo frame in moto, senza inversione | mediana **106.2**, media 106.3, p90 135.3, p95 **148.6**, max 189.9 ms (N=34) | 1.3 |
| ... roll (N=17) | mediana 114.9, media 118.1, p95 167.4 (up 104.8/101.2/119.4; down 133.0/137.1/180.1) | roll/down piu' lento, p = 0.008 |
| ... pitch (N=17) | mediana 82.5, media 94.5, p95 131.8 (up 81.4/92.7/128.1; down 88.3/96.2/129.1) | up/down non distinguibili |
| **ritardo d'anello grezzo** = test + 7.8 ms | ALL 114 / 114 / 156 (med/media/p95); roll 123 / 126 / 175; pitch 90 / 102 / 140 | ritardo + mezzo periodo |
| ritardo d'anello continuo (test - T/2 + tPc) | ALL ~90 / 90; roll ~98 / 101 (up 88/85, down 116/120); pitch ~66 / 78 | da usare se il modello campiona gia' a T con ZOH |
| outlier ritardo | 213.5 e 431.6 ms (pitch, inversione) + 3 timeout su 5 inversioni | il test non misura il gioco (step 3 deg < banda 3.3 deg) |
| latenza camera esposizione->arrivo | ~50-55 ms (N=1, Session 4) | non verificabile da questi dati |
| gioco + attrito all'inversione (angolo inviato) | **roll 3.3 deg (3.1-3.4, riproducibile)**, **pitch 2.8 deg (2.6-3.1, +-0.3 tra rampe)** | rampe (2.2); in px-> deg non serve scala |
| banda residua con comp (unita' des) | roll 1.3-1.4 (comp 2.0, hyst 0.15); pitch 0.8 (comp 1.8, hyst 0.15) | atteso: banda_sent - comp + hyst |
| stick-slip: salto mediano (max) senza comp | roll 0.42 (1.17) deg; pitch 0.23 (0.39) deg | scala px/deg: roll 2.1 (2.1-2.5), pitch 3.4 (3.1-3.9), +-25% |
| stick-slip con comp | roll 0.29-0.43 (0.53) deg; pitch 0.20-0.23 (0.68) deg | |
| spaziatura tra salti | 0.1-0.3 deg di comando | |
| rumore posizione a pallina ferma | sigma bianco 0.03-0.06 mm (x e y); con deriva lenta 0.04-0.14 mm; ptp 0.1-1.0 mm | 3.3 |
| rumore velocita' filtrata a riposo | sigma_v 0.5-0.9 mm/s per asse (p99 |v| 1-4 mm/s) | filtro EMA 4.5 Hz alpha ~0.58 |
| rumore comando pre-comp a riposo | 0.014-0.027 deg (kd*v) | isteresi 0.35-0.40 = >10 sigma a riposo; p99 in moto lento 0.13-0.42 |
| ball_found (controllo reale, dalla prima pallina) | R1 93.0%, R2 94.8% (100% nel blocco oscillante) | 3.4 |
| buchi | R1: 15 in 58.9 s: 11 da 1-4 frame (50-250 ms), 4 da 14-16 frame (0.7-0.83 s -> failsafe); R2: 3 (1, 2, 29 frame) | all'uscita da un buco: LPF azzerato, v = 0 |
| outlier rilevazione | 3 (R1) + 2 (R2) frame isolati con salto 15-60 mm | rarissimi |
| failsafe | >500 ms senza pallina o fuori geofence (x ~ 190 mm) -> comando trim (2.0, -0.9), reset PID + compensatori (e LPF se persa) | R1: 253 righe, R2: 142 righe nella finestra PWM |
| compensatore | identico a `control.py`, ricostruito entro 0.005 deg | flip R1: 70 roll / 84 pitch in 63.6 s; R2: 33/40 in 19.9 s |
| oscillazione R2 (validazione) | T ~1.15-1.26 s (0.8-0.9 Hz), x rms 24 mm / semi-ptp 37 mm, y rms 19.6 / 30 mm; cmd rms roll 2.8 / pitch 4.0 deg; fase pos vs pitch -68/-78 deg; saturazione ~10% righe; integrale max 63% del limite | 4 |

---

## 7. Numeri dell'handoff che NON tornano (o tornano solo in parte)

| # | handoff dice | dai dati | gravita' |
|---|---|---|---|
| 1 | Corsa #1: "pallina **stabilizzata** rumore +-0.16 mm a (125.1,133.1), comando fermo (+0.80,-0.15)", N = 2243, 110.3 s | **PWM spento da t = 70.72 s** (803 righe, nessuna scrittura seriale, ACK = -1): comando mai inviato, tenuta NON in anello chiuso. Controllo reale 63.6 s (dalla pallina: ~59 s). Sotto controllo la pallina e' ferma 2.3 s (68.4-70.67) a (125.5,133.1) con cmd inviato (1.39,-0.65) e 6.7 s (48.4-55.1) a (169.5,112.6) con cmd (2.11, 0.89) | **ALTA** |
| 2 | Corsa #2: N = 837, 41.5 s, ball_found 87.8%, "continui scatti di backlash (145 roll, 239 pitch >1 deg)" | PWM attivo 30.3 s (spento ultimi 4.3 s); 100% found nel blocco oscillante 16.95-36.81 s. I conteggi 145/239 tornano (146/240 senza failsafe) ma solo 33/40 (blocco) - 38/47 (finestra) sono flip del compensatore: ~70% e' salto del PID. Integrale NON arriva al limite 200 (max 126.8) | MEDIA |
| 3 | tPc = 0.0048 s (steady) / 0.0091 s (con UI) | **7.7-8.1 ms** nelle corse reali (mediana 7.7/8.2, p95 11.3/11.7); t_queue_ms 4.3 ms (polling Tk 8 ms) | MEDIA |
| 4 | L totale = mediana 0.109 + tPc = 0.114-0.127 s | Per le prove SENZA inversione: mediana 106.2, p95 148.6 (anello 114/156). I 109/118 mescolano 2 rilevazioni da inversione (213, 432 ms). Tutti e 3 i timeout "da gioco" e le 2 rilevazioni lente sono inversioni di moto; 1 timeout (prova 16) e' artefatto di soglia (peak 30.3 vs soglia 30.29). In piu' il valore contiene T/2 = 24.5 ms di fase casuale | MEDIA (dipende da come il modello usa L) |
| 5 | Banda morta: senza comp ~3.1 roll, ~2.7 pitch (2.6-2.9) | roll 3.1 ("flat") / 3.2-3.4 all'onset: OK limite basso; pitch 2.9 ("flat") / 3.0-3.1 all'onset in rampa non comp.; 2.6 solo nella rampa comp. (unita' sent) -> pitch 2.6-3.1, non riproducibile +-0.3 | BASSA |
| 6 | Con comp 1.2/1.0: residuo ~1.8-2.1 deg | **Non misurato** (nessuna rampa con 1.2/1.0); atteso in unita' des 2.5 roll / 2.0-2.5 pitch (include l'isteresi 0.40, che l'handoff trascura). Le cifre 1.3/0.8 sono corrette ma riferite a comp 2.0/1.8 e hyst 0.15 | MEDIA |
| 7 | Stick-slip ~0.3-0.6 deg "su entrambi gli assi" | roll: mediana 0.3-0.45, max 0.5-1.2 deg (OK); pitch: mediana 0.2, max 0.4-0.7 (cifra al piu' un massimo). Scala px/deg non e' nei file (stimata, +-25%) | BASSA |
| 8 | T = 0.049 s (48.7-49.2 ms, 20.5 FPS) | Media OK (48.90), ma periodo quantizzato: 48.0 ms (94.4%) o 64.0 ms (5.6%), nessun valore intermedio | BASSA (cambia come si modella il jitter) |
| 9 | "L'asimmetria su/giu'" (implicita nelle tabelle: roll 104.8 vs 133.0; pitch 82.2 vs 99.9) | Roll up/down e' reale (p = 0.008) ma NON dovuto al gioco (nessuna di quelle prove e' inversione): ROI/soglia o carico; pitch up/down non significativa (p = 0.67) | INFO |
| 10 | Shift omografia H0 (1.4 mm roll +6 deg, 11.2 mm pitch +6 deg), L_cam 0.0634 s (N=1), esposizione bloccata | **Non verificabile** con i file ricevuti (nessun dato sorgente) | INFO |
| OK | N, miss, mediana, media, min, max, p95 per gruppo della latenza (36/40 valide, 4 timeout); ball_found 85.9% e 87.8% sul file; N = 2243/837; errore stazionario (21.1, 34.6) mm e comando (0.80,-0.15) come valori calcolati; Kg = 122.3 (e 102.7 per cava); compensatore gia' in `control.py`; range R2 x[25.7,165.7] y[42.1,177.1] (finestra PWM senza failsafe); banda morta con comp 1.3 roll / 0.8 pitch (a 2.0/1.8/0.15) | | |
