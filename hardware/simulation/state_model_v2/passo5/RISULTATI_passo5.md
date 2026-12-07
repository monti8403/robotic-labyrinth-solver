# Passo 5 (07/12): banco di oggi, replica delle due corse, PID con ki > 0

## Configurazione consigliata (FINALE, sostituisce le provvisorie)

**A, consigliata** (richiede la modifica di 2 righe in `control.py`, sotto):
```json
"kp": 0.025, "ki": 0.008, "kd": 0.025, "integral_limit": 200.0,
"backlash_roll_deg": 3.2, "backlash_pitch_deg": 2.8, "backlash_hysteresis_deg": 0.20
```
```python
# control.py, SingleAxisPID.update: al posto della riga "proposed_int = ..."
e_int = error_mm if abs(error_mm) >= 5.0 else 0.0   # entro +-5 mm l'integrale si ferma: niente caccia dentro il gioco
proposed_int = max(-self.integral_limit, min(self.integral_limit, self.integral + e_int * dt_s))
```
**B, se non volete toccare il codice**: `kp 0.025, ki 0.004, kd 0.025, integral_limit 400, backlash_roll 3.4, backlash_pitch 3.0, hysteresis 0.20`.

Trim invariati (roll 2,0 / pitch -0,9). Compensazione = banda morta misurata alle rampe (angolo inviato: pitch 2,8, roll 3,3): oggi era meno della meta' ed e' la causa principale della caccia.

**Comportamento atteso (modello, gradino ~50 mm da fermo, 432 scenari: ritardo 110-190 ms, gioco +-0,4, livello sbagliato fino a 1,4 gradi, stick-slip e servo lento, spostamento apparente del pitch 0/+1,9 mm/grado):**

| | A (con modifica) | B (senza modifica) |
|---|---|---|
| errore finale mediano | **4,4 mm** | 6,2 mm |
| entro +-8 mm (tutti gli scenari) | 79% | 62% |
| entro +-8 mm, servo e misura nominali | **99%** | 83% |
| picco-picco finale mediano | 4 mm (ferma) | 11 mm (caccia lenta) |
| tempo per restare entro +-8 mm (mediana) | ~8-9 s | ~23 s |
| saturazione +-6 a regime | mai | mai |
| casi peggiori | 25-28 mm: servo lento (30 gr/s, stick-slip 0,6) + gioco vero 0,4 piu' grande | 30-38 mm: ritardo 190 + spostamento apparente +1,9 mm/grado |

Nessuna configurazione PID provata (oltre 50 000 simulazioni) da' +-5 mm con picco-picco <= 5 mm in TUTTI gli scenari: col gioco di oggi la garanzia robusta e' "entro +-8 mm quasi sempre se servo e misura sono come al banco". Fiducia media: il modello riproduce ampiezza e saturazione della #2, non il periodo (1,5-1,7 s contro 1,2 s) se non con l'ipotesi omografia.

---

## Dati e codice (verificato)

- **Codice replicato esattamente**: rigiocando su `x_filt, vx, dt` dei log il PID + compensatore + taglio (porting di `control.py`), i comandi coincidono con `roll_cmd_deg / pitch_cmd_deg` entro 0,02 gradi in tutta la finestra a PWM armato di entrambe le corse (concorda con l'analisi indipendente).
- **PWM armato solo in parte** (scrittura seriale > 0): #1 da 7,1 a 70,7 s, #2 da 6,6 a 36,9 s. Fuori da queste finestre i comandi sono calcolati e registrati ma NON inviati. Quindi: la "tenuta stabile" della #1 a (+21, +35) mm dopo 70,7 s e' a servo spenti (sotto controllo la pallina e' ferma solo 2,3 s in quel punto e 6,7 s a e_x = -65 mm); i picchi a +-6 della #2 prima di 6,6 s vengono da **falsi rilevamenti in (4,5; 24,6) mm** (macchia scura nell'angolo) a servo disarmati: da mascherare in `vision.py`.
- **Kg confermato dai log**: accelerazione della pallina (parabola su 7 frame) contro comando ritardato: x = -116 / -130 mm/s^2 per grado di pitch, y = +106 / +123 per grado di roll (corse #1 / #2), modello 122,3. Accoppiamento tra assi trascurabile (<= 8 mm/s^2 per grado).
- **Ritardo efficace comando scritto -> frame (stima dai log)**: 170-205 ms; il test a gradino (inizio del moto) da' 106 ms di mediana senza inversioni.
- **Livello vero del pitch ~0,0 gradi** (trim -0,9): stima dai fit delle due corse (x: livello -0,02 / +0,01 gradi). Roll: livello ~1,8 gradi (trim 2,0). Da confermare al banco (vedi cosa misurare).
- Frame: 48 ms (94%) o 64 ms (6%), media 49 ms. Rumore della posizione a pallina ferma 0,03-0,14 mm. Pallina persa: quasi solo ai bordi; nelle fasi al centro 0 frame persi.
- Oscillazione vera della #2 (17-37 s, analisi): rms 24 mm (x) e 20 mm (y), periodo 1,15-1,26 s, comando a +-6 nel ~10% dei frame, integrale max 63% del limite.

## Passo 1: modello e replica (aggiornato)

File: `passo5\simula_banco.m` (simulatore discreto, N prove insieme come colonne, fisica 1 ms, controllo a ogni frame con il codice di `src/` replicato: filtro e reset di `vision.py`, PID con integrazione condizionata, mappa assi, compensatore picco/valle sul comando assoluto, hold dei comandi nei buchi < 500 ms, failsafe con reset). `rigioca_controllo.m` = porting di `control.py` verificato sui log. `rigioca_comandi.m` + `fit_ritardo.m` = comandi registrati rigiocati sul modello attuatore + pallina.

**Parametri del modello (nominali e campo provato):**

| parametro | nominale | campo per la robustezza | fonte |
|---|---|---|---|
| Kg | 122,3 mm/s^2/grado | - | 5/7 g; dai log 106-131 |
| frame | 48 ms (94%) / 64 ms (6%) | - | CSV |
| ritardo puro d'anello L (camera + PC + seriale + servo) | 150 ms | 110-190 ms | rigioco dei comandi (sotto) e ampiezza della #2 |
| gioco del piano b (pitch / roll) | 2,6 / 3,0 gradi | +-0,4 | rampe: banda inviata 2,8 / 3,3 meno il salto stick-slip |
| salto stick-slip del servo ds (pitch / roll) | 0,2 / 0,4 gradi | fino a 0,4 / 0,6 | rampe (analisi) |
| velocita' servo | 56 gr/s di piano | 30 | passo 4 / ipotesi carico |
| livello vero - trim (pitch / roll) | +0,9 / -0,2 gradi | pitch +0,4...+1,4, roll -0,7...+0,3 | fit accelerazione-comando delle due corse |
| rumore posizione | 0,1 mm | - | finestre ferme |
| pallina persa | 2% dei frame | - | (al centro quasi 0%) |
| spostamento apparente con il pitch (omografia fissa) | 0 | 0 / +1,9 mm/grado | IPOTESI dal check H0 (11,2 mm a 6 gradi), segno ignoto |

**Ritardo dai log (rigioco).** Stesso stimatore (accelerazione su 7 frame contro comando ritardato) su log veri e su modello: il vero da' 170-205 ms comando -> frame e Kg 107-131; il modello del passo 4 (PC->servo 12 ms, servo 56 gr/s) da' 120-170 ms. Per tornare serve PC->servo 70-100 ms (o servo ~30 gr/s): ritardo puro d'anello ~140-170 ms. Il test a gradino (inizio del moto, 106 ms senza inversioni) misura l'inizio del movimento, non il ritardo "medio" che conta per la stabilita'. **Il ritardo efficace e' ~150 ms, non ~90.**

**Replica corsa #2** (dall'armamento a 6,6 s, ball a (144,6; 131,2) ferma, gioco 2,6/3,0, compensazione di allora 1,4/1,6):

| | rms x / y | periodo | comando a +-6 |
|---|---|---|---|
| vera (17-37 s) | 24 / 20 mm | 1,15-1,26 s | ~10% |
| modello L 150 | 9-10 / 12 mm | 1,6-1,7 s | 0% |
| modello L 170 | 19 / 16 mm | 1,5-1,6 s | 6-7% |
| modello L 190 | 26 / 20-21 mm | 1,6-1,7 s | 13-14% |
| modello L 130-150 + spostamento pitch +1,9 mm/grado | 16-20 / 10-11 mm | x 1,1-1,3 s | 6-8% |

Ciclo limite riprodotto (ampiezza e saturazione a L 170-190), periodo del modello piu' lungo del 30% senza l'effetto omografia; con lo spostamento apparente del pitch (+1,9 mm/grado) il periodo in x torna (1,1-1,3 s) ma il segno di quell'effetto non e' misurato.

**Replica corsa #1** (da 40,4 s, ball a (47,5; 127,5)): il modello resta fuori centro di decine di mm come il vero (x medio +24...+27 mm, y fermo a +29 mm; vero a fine controllo +21,5 / +34,6 mm), ma in x continua a oscillare (picco-picco 30-55 mm) mentre il vero si ferma dopo ~25 s. Le due posizioni ferme vere sotto controllo (A: e_x = -65 mm con pitch inviato +1,79 gradi sul trim; B: (-21,5; -34,6) mm) sono compatibili con il modello: livello pitch +0,9 sul trim e meta' gioco 1,3 gradi.

## Passo 3: perche' la #2 va in ciclo limite

Corsa #2 rifatta col modello dall'armamento, togliendo un ingrediente per volta (sez. 4 dello script, ultimi 20 s, rms x / y):

| variante | L 150 ms | L 190 ms |
|---|---|---|
| #2 com'era (comp 1,6/1,4) | 8 / 11 mm, pp 33-35 | 26 / 20 mm, pp 76, 14-15% a +-6 |
| ki = 0 | ferma a (40, 33) mm: non parte | idem |
| senza gioco | 0,5-0,7 / 2,6 mm | 0,5 / 8 mm, pp 25 |
| gioco compensato esatto | 1 / 2-3 mm | 19 / 10 mm, 11-14% a +-6 |
| kp, kd di #1 (comp di #2) | 12 / 16 mm | 14 / 20 mm |
| kp, kd della A (comp di #2) | 16-19 / 20-22 mm | 16 / 21 mm |

Meccanismo: **(1) la compensazione 1,4/1,6 e' circa meta' del gioco vero (2,6/3,0)**: il piano resta fermo finche' il comando non attraversa il gioco residuo, la pallina accelera, il PID inverte e il comando deve riattraversare il gioco: e' un ritardo aggiuntivo che dipende dall'ampiezza, quindi un ciclo limite che nessun guadagno elimina (anche con i guadagni della A restano 16-22 mm). **(2) kp 0,05 / kd 0,038 sono al limite col ritardo efficace**: a L 190 oscillano anche senza gioco (y pp 25) e con compensazione esatta saturano a +-6. L'integrale non e' la causa (63% del limite, < 0,8 gradi); senza integrale la pallina non parte affatto (P da solo non supera gioco + errore di livello), quindi ki > 0 serve.

## Passo 4: robustezza delle configurazioni (sez. 5 dello script)

432 scenari per configurazione, 80 s, gradino 50 mm da fermo su entrambi i lati del gioco: L 110/150/190 ms, gioco vero -0,4/0/+0,4, livello pitch +0,4/+0,9/+1,4 e roll -0,7/-0,2/+0,3, spostamento apparente del pitch 0/+1,9 mm/grado, servo nominale (56 gr/s, salto 0,2/0,4) o lento e appiccicoso (30 gr/s, salto 0,4/0,6), rumore 0,1 mm, 2% di frame persi. Criterio pieno: ultimi 20 s con |e| <= 8 mm, picco-picco <= 5 mm, mai a +-6.

| config | criterio pieno | entro 8 mm | entro 8 mm, servo nominale e kH 0 | |e| max mediana / peggiore | tempo entro +-8 mm mediana |
|---|---|---|---|---|---|
| corsa #1 | 0% | 0% | - | 40 / 94 mm | mai |
| corsa #2 | 0% | 0% | - | 46 / 94 mm | mai |
| **A** | **53%** | 79% | **99%** | **4,4** / 28 mm | 8,5 s |
| B (senza modifica) | 10% | 62% | 83% | 6,2 / 38 mm | 23 s |

Casi peggiori della A (25-28 mm): gioco vero piu' grande del previsto (+0,4, compensazione corta di 0,2) insieme al servo lento e appiccicoso. Nella variante con compensazione +0,4 il guasto si sposta sulla sovracompensazione (gioco -0,4: 56% entro 8 mm) e sullo spostamento apparente +1,9 mm/grado (62%); il livello sbagliato di +-0,5 gradi quasi non conta (78-80%): lo assorbe l'integrale. Ricerca: 648 + 12 configurazioni x 32-432 scenari (script di appoggio nello scratchpad, non consegnati); kd > 0,030 o compensazione > gioco + 0,4 peggiorano sempre i casi lenti.

## Limiti del modello

- Il periodo della #2 non torna senza l'ipotesi omografia (modello 1,5-1,7 s, vero 1,15-1,26 s): manca qualcosa di veloce nell'asse x (spostamento apparente della misura col pitch, o un ritardo che non e' puro). Il segno di quell'effetto e' supposto.
- Ritardo tarato indirettamente (stimatore accelerazione-comando e ampiezza della #2), non misurato con un gradino a regime: 150 ms nominale, ma tutto il campo 110-190 e' plausibile.
- Gioco statico e simmetrico (banda delle rampe meno il salto stick-slip); quello vero puo' dipendere dalla posizione e dal carico della pallina.
- La #1 sotto controllo si ferma fuori centro dopo ~25 s, il modello continua a oscillare in x: attrito di primo distacco della pallina/piano piu' alto del modello (0,1 gradi).
- Falsi rilevamenti (angolo (4,5; 24,6) mm) non modellati: con servo armati darebbero colpi a +-6.

## Cosa misurare al banco (in ordine di utilita')

1. **Prova della A** con il log: errore negli ultimi 20 s, picco-picco, quante volte il comando tocca +-6. Se oscilla con periodo ~1,2 s e ampiezza che cresce: kp 0,020. Se si ferma fuori centro di 8-15 mm senza muoversi: alzare `backlash_*` di 0,2. Se trema a 3-5 mm intorno al target: abbassare `backlash_*` di 0,2.
2. **Livello vero con controllo spento**: pallina al centro, cercare a mano il pitch/roll a cui resta ferma (stima dai log: pitch ~0,0 contro trim -0,9; roll ~1,8 contro 2,0). Se confermato, mettere il trim pitch a 0,0.
3. **Spostamento apparente col pitch**: pallina ferma, piano a +3 e -3 gradi di pitch tenendola con un dito, leggere x_raw: se cambia di ~5 mm, l'omografia fissa sposta la misura e spiega il periodo corto.
4. **Gradino di comando a regime** (pitch +2 -> -2 gradi con pallina ferma su un bordo): tempo fra la scrittura seriale e il primo movimento della pallina, per fissare L.
5. **Maschera in `vision.py`** per l'angolo (4,5; 24,6) mm (o scartare i salti > 60 mm fra due frame).

## File

- `passo5\passo5_banco0712.m` - script principale (F5): sez. 1 verifica del codice sui log, 2 Kg e ritardo, 3 replica delle due corse, 4 meccanismo, 5 robustezza di #1, #2, A, B, 6 figure (salvate come `figura_1.png`, `figura_2.png`). Tempo ~4-5 min.
- `passo5\simula_banco.m` - simulatore vettorizzato (banco + codice di `src/`).
- `passo5
igioca_controllo.m` - porting di `control.py` rigiocato sui log.
- `passo5
igioca_comandi.m`, `passo5it_ritardo.m` - rigioco ad anello aperto dei comandi e stima del ritardo.
- `passo5\output_passo5.txt` - output dell'ultima esecuzione.
