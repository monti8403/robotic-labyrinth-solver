# Passo 5 (Python, ricerca vettorizzata) — risultati

## Configurazione consigliata (definitiva del modello, ~18:20)

```json
"kp": 0.025, "ki": 0.003, "kd": 0.025, "integral_limit": 200.0,
"backlash_roll_deg": 3.0, "backlash_pitch_deg": 3.0, "backlash_hysteresis_deg": 0.2
```
Nessuna modifica al codice (la zona d'integrazione non migliora nulla nel modello).

Atteso (pallina piena, ritardo equivalente 220 ms, gioco misurato, 5 seed, gradini ±30/±50 mm, partenze sui due lati del gioco):
- nominale: errore massimo negli ultimi 20 s mediana 6–7 mm, oscillazione lenta residua ~12 mm picco-picco (ciclo limite da attrito a scatti del servo), niente saturazione, nessuna pallina persa;
- con dispersione (ritardo 170–270 ms, gioco ±0,25°, trim ±0,25°, attrito 0,3–0,6°): mediana 7,5 mm, 90% entro 10–12 mm, peggior caso 26–30 mm; mai saturazione o pallina persa.
- L'integrale serve: con ki = 0 (stessi kp/kd) nella dispersione la pallina resta a ~16 mm (errore di trim non recuperato).

Seconda scelta prudente (kp più basso, meno sensibile a un ritardo maggiore): `kp 0.020, ki 0.005, kd 0.024, integral_limit 100, backlash_roll_deg 3.3, backlash_pitch_deg 3.0, hysteresis 0.2` → nominale 7–8 mm, dispersione simile.

Fuori dai margini: con ritardo > ~270 ms, attrito 0,6° e trim sbagliato insieme, ciclo limite fino a ±25–30 mm (lento, senza saturazione). Isteresi 0,4 al posto di 0,2: errore sale a 9–10 mm nominali (il compensatore cambia verso troppo tardi). Compensazione molto sotto la banda (come 1,2/1,0 o 1,6/1,4 delle corse di oggi): ciclo limite 50–100 mm, come al banco.

**Il ±5 mm con picco-picco ≤ 5 mm non è raggiungibile con nessun PID in questo modello**: il residuo viene dall'attrito a scatti (0,3–0,6°) di servo/giunti, non dai guadagni. Per scendere sotto serve ridurlo meccanicamente (alimentazione: due MG945 assorbono fino a 1,2 A ciascuno in stallo contro 1,5 A dell'alimentatore; rigidità e gioco dei collegamenti).

## Meccanismo del ciclo limite della corsa #2 (dal modello, asse roll, 3 seed)

Con kp 0,05 / ki 0,006 / kd 0,038 il solo anello lineare con 220 ms è stabile (1,8 mm p2p). Con gioco + attrito e compensazione 1,6 il ciclo è 51 mm (max 100). Togliere l'integrale non cambia (55 mm); abbassare kp/kd a 0,025 non cambia (57 mm); portare la compensazione a 3,0 lo dimezza (27 mm); tutta la configurazione consigliata 11 mm. Causa principale: **gioco sottocompensato + attrito a scatti del servo, con ritardo lungo**; l'integrale con limite 200 non è il motore del ciclo.

Limiti: ritardo equivalente tarato a ~220 ms solo sulla scala delle oscillazioni (non una misura diretta); resistenza al rotolamento della pallina leggera, falsi rilevamenti (picchi di velocità) e buchi > 500 ms (failsafe, che riporta il compensatore a verso 0) non modellati nella ricerca. Da misurare al banco: la configurazione consigliata dal punto (104, 98,5) con gradini di 30–50 mm su entrambi gli assi; se l'oscillazione supera ~15 mm p2p, provare la seconda scelta.

## Configurazione provvisoria (17:58 circa, stage 1) — superata

`kp 0.025, ki 0.005, kd 0.025, integral_limit 200, backlash_roll_deg 3.0, backlash_pitch_deg 3.0, backlash_hysteresis_deg 0.4` (nessuna modifica al codice).

Atteso dal modello: niente divergenza né saturazione persistente; nel caso peggiore (ritardo 270 ms, gioco ±0,5°, trim sbagliato di 0,5°) la pallina resta entro circa ±15 mm con un'oscillazione lenta fino a ~30 mm picco-picco; nel caso nominale meglio (in calcolo). **Fiducia media**: il modello replica le corse di oggi solo con un ritardo equivalente di ~220 ms (vedi sotto). Il ±5 mm con p2p ≤ 5 mm NON è raggiunto da nessuna configurazione nei casi d'angolo: il limite è l'attrito a scatti del servo (stick-slip 0,3–0,6°), non i guadagni.

## Replica delle corse del 07/12

- Regressione accelerazione della pallina ↔ comando ritardato sulle due corse (tratti oscillanti): guadagno 87–128 mm/s²/° (Kg modello 122,3: **pallina piena confermata**), ritardo comando → frame **185–225 ms** (+8 ms di PC). Il test a gradino (109 ms) misura il primo movimento del piano con un gradino di 3°; in anello chiuso, con comandi piccoli, gioco e attrito a scatti, il ritardo efficace è ~200 ms (come i 231 ms "apparenti" del 02/12).
- Corsa #1 (171330) **non era stabile**: dal CSV oscilla 90–110 mm picco-picco con periodo 1,5–2,6 s e comandi fino a ±6° (t 14–29, 41–47, 56–66 s), interrotta da failsafe. La "pallina ferma a 21/35 mm" (t > 67 s) è uno stato bloccato dopo un failsafe: il compensatore riparte con verso 0 (nessuna compensazione) e con la pallina ferma il comando non si muove più → resta fermo nel gioco pieno. Anche a t 48–55 la pallina resta ferma a 65 mm dal target con 1,8° di comando: possibile resistenza al rotolamento della pallina leggera, non modellata.
- Corsa #2 (172313): oscillazione 130–140 mm picco-picco, periodo 1,2–1,8 s, saturazione. Picchi di velocità isolati (vx 414 mm/s con posizione ferma, t 4,0 e 6,5 s): falsi rilevamenti → kd·v satura il comando per un frame e "calcia" la pallina. Probabile effetto di `v_high 105` e `min_circularity 0.30`.
- Modello (`replica.py`): con ritardo 121 ms le due corse danno 45–55 e 20–25 mm p2p senza saturazione (troppo poco); con **ritardo equivalente 230 ms** danno 60–80 mm (corsa #1) e 60–130 mm con saturazione e pallina persa in 3/12 casi (corsa #2): stessa scala del vero. Nominale della ricerca: L = 220 ms, scenari 170/220/270 ms.

## Parametri del modello per asse

Kg 122,3 mm/s²/°; T 49 ms; filtro 4,5 Hz come vision.py; rumore 0,15 mm; buchi 0,6%/frame lunghi 1–6 frame con hold del comando; Lact 20 ms; servo 56 °/s, attrito: parte a ds = 0,45°, si ferma a 0,018°; gioco b roll 2,65°, pitch 2,25° (banda all'inversione misurata 3,1/2,7 = b + ds); clamp assoluto con trim (roll [−8, 4], pitch [−6,9, 5,1] relativi).

## Stage 1 (32400 configurazioni per asse × 16 scenari d'angolo)

Nessuna configurazione passa i criteri stretti (±8 mm, p2p ≤ 5 mm) in tutti gli scenari d'angolo. Migliori (peggior caso max |e| / p2p): kp 0,025, kd 0,025, ki 0,003–0,008, integral_limit 100–300, isteresi 0,2–0,4, B 3,0 su entrambi gli assi → roll ~15/13 mm, pitch ~15/25 mm. La zona d'integrazione (e_zona) non cambia quasi nulla → non serve modificare il codice. B migliore = limite superiore della griglia (3,0) e kd/kp migliore = 1,0 (limite): stage 2 allarga la griglia.

## Stage 2 (1080 configurazioni per asse × 216 scenari × 3 seed, attrito 0,3/0,6)

Nessuna passa i criteri stretti in tutti gli scenari (peggior caso 20–25 mm, p2p 30–45 mm). Finalisti confrontati in `finali.py` (nominale e dispersione, 5 seed): vedi sezione in testa.

## File

`sim.py` (simulatore + autoverifica), `replica.py` (corse del 07/12), `search.py` (stage1/stage2, json dei risultati), `finali.py` (confronto finalisti).
