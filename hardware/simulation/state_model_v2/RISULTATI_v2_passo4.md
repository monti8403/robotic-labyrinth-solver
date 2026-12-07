# Passo 4 v2 (07/12): pallina piena 20 mm

Script: `modello_stato_v2\passo4\passo4_nonlineare.m` (rigenera `modello_passo4.slx`). Output grezzo finale: `passo4\output_v2.txt`. Esecuzione MATLAB R2026a in batch, exit 0, nessun errore (figure e `open_system` non hanno dato problemi: `open_system` e' saltato da `usejava('desktop')`, figure create e non salvate), nessun aggiramento necessario.

Fisica (bloccata): rotolamento puro, a = g sin(theta)/(1 + J/(m r^2)). Sfera piena J = 2/5 m r^2, K = 5/7 g. Kg nuovo = 9810*5/7*pi/180 = 122,3 mm/s^2 per grado (cava: 102,7). Rapporto cava/piena = 0,84.

## 1. Modifiche (numeri di riga del file v2 attuale)

| Riga | Prima (originale) | Dopo (v2) |
|---|---|---|
| 1 | - | aggiunta: `v2 07/12: pallina piena 20 mm, J = 2/5 m r^2 (prima cava 2/3) ...` |
| 24-26 | `g = 9810;  Kg = g*3/5*pi/180;` | `KgLog = g*3/5*pi/180` (cava 14 mm, solo log 02/12) e `Kg = g*5/7*pi/180` (piena 20 mm) |
| 36-37 | `dsRoll = 4.8 - b - 2*0.1;` | invariato + commento: rotolamento 0,1 gradi misurato con la cava, **da rimisurare** con la piena |
| 67 | `base = {'Kg',Kg, 'T',T, ...}` | `Kg` tolto da `base` (era la trappola: `base` e' condivisa da replica e prove) |
| 70 | `veri = {'kp',0.18, ...}` | `veri = {'Kg',KgLog, 'kp',0.18, ...}`: replica/taratura del log con la cava |
| 94-96 | `P = ss(..,[0; Kg],..)`, `Pd` | invariati (Kg piena, sez. 3). Aggiunto `PdLog` (KgLog) solo per il controllo di riga 108 |
| 101 | `progetta(Smax(s), Pd(0.150), T, al, be)` | `progetta(..., KgLog/Kg)` (vedi correzione griglia sotto) |
| 107-111 | `assert(isequal(round(prog(1,:)*1e4), [350 34 275]))` | l'assert ora controlla il progetto con la cava (`progLog`, griglia scala 1): con la piena i guadagni cambiano e l'assert originale sarebbe fallito. Stampa anche il rapporto piena/cava |
| 129 | `simula({'kp',prog(s,1), ...})` | `simula({'Kg',Kg, 'kp',prog(s,1), ...})`: prove a gradino sez. 4 con la piena |
| 217, 219 | `function gn = progetta(Smax,Pp,T,al,be)`, `kpG = 0.005:0.0025:0.12;` | `progetta(..., sc)`, `kpG = (0.005:0.0025:0.12)*sc;` (correzione del coordinatore, vedi sotto) |

**Correzione griglia (richiesta dal coordinatore, applicata e rieseguito tutto).** La griglia di ricerca `kpG` (passo 0,0025) non scala con Kg: con la piena la ricerca cadeva su un nodo diverso (prima esecuzione: S <= 10% = 0,0325 / 0,0038 / 0,0250, rapporti 0,93 / 1,12 / 0,91 sul vecchio, cioe' un anello DIVERSO: Kg*kp +10,6%, Kg*ki +33%). Ho scalato la griglia con `sc = KgLog/Kg = (3/5)/(5/7) = 0,84`. Differenza rispetto alla riga indicata dal coordinatore: `sc` e' un argomento di `progetta` (non scritto fisso dentro) perche' il controllo con la cava (riga 108) deve usare la griglia originale (`sc = 1`), altrimenti non ritrova 350/34/275 e l'assert cade. La prima esecuzione (griglia non scalata) e' scartata, conservata in `passo4\output_v2_prima_correzione_griglia.txt`.

### Assegnazione di ogni uso di Kg

| Uso | Valore |
|---|---|
| Sez. 1 (lettura log) | nessun Kg |
| Sez. 2 taratura (Lcam, velocita' servo, accelerazione, inversioni, rms) via `simula([veri, ...])` | **KgLog** (cava) |
| Figura 1 (replica corsa 02/12, usa `replay{k}` di sez. 2) | **KgLog** |
| `dExtra` (76 ms, inversioni vere vs replica; poi ritardo in piu' in sez. 4) | **KgLog** (deriva dalla replica) |
| Sez. 3 `P`, `Pd`, `progetta`, `anello` (3 progetti, tabella lineare) | **Kg** (piena); griglia scalata 0,84 |
| Sez. 3 controllo `progLog` (S <= 10%) | **KgLog**, griglia scala 1 (solo verifica) |
| Sez. 4 prove a gradino 20 mm (5 configurazioni x 3 progetti) | **Kg** (piena) |
| Blocco Simulink `Kg` (Gain) | legge la variabile iniettata con `setVariable`: KgLog in sez. 2, Kg in sez. 4 |
| Variabile `Kg` nel workspace a fine script (per ripremere Run) | Kg piena |

Invariati: b, dsRoll, dsOff, satLo/satHi, intLim, tauS, Lact, wE0r2, T, fc.

## 2. Taratura sez. 2 vs originale: IDENTICA (trappola superata)

Corsa vera (sez. 1, identica): primo gradino 116 ms e 359 mm/s^2, inversioni [193 257 211] ms (media 220).

| Servo | Lcam v2 | Accel. v2 | Inversioni v2 [ms] | rms v2 | Originale (report) |
|---|---|---|---|---|---|
| 56 gr/s | 61 ms | 302 | [155 145 133 142] | 20,8 mm | 61 ms, 302, 133-155, 20,8 mm |
| 40 gr/s | 44 ms | 301 | [154 144 135 141] | 18,8 mm | 44 ms, 301, 135-154, 18,8 mm |
| 30 gr/s | 26 ms | 296 | [152 194 146] | 11,0 mm | 26 ms, 296, 146-194, 11,0 mm |
| 22 gr/s | 2 ms | 285 | [195 253] | 14,1 mm | 2 ms, 285, 195-253, 14,1 mm |

Riferimento per le prove (come originale): servo 56 gr/s, Lcam 61 ms; il modello reagisce 76 ms prima della corsa vera alle inversioni (`dExtra`, come originale).

## 3. Progetti (sez. 3, anello lineare, piena, griglia scalata)

Controllo stampato: con la cava la ricerca ridà 0,0350 / 0,0034 / 0,0275 (= passo 3 originale, assert ok); con la piena 0,0294 / 0,0028 / 0,0231, rapporti 0,840 / 0,824 / 0,840 (il ki e' 0,824 e non 0,840 solo perche' la bisezione tronca a 1e-4: 0,00286 -> 0,0028).

| Progetto | v2 kp / ki / kd | sovraelong. / assest. 5% / fuori bolla 0,5 gradi < 2 mm | Vecchio kp / ki / kd | sovraelong. / assest. / fuori bolla | Atteso (vecchio x 0,84) |
|---|---|---|---|---|---|
| S <= 10% | 0,0294 / 0,0028 / 0,0231 | 8% / 5,9 s / 22,3 s | 0,035 / 0,0034 / 0,0275 | 8% / 6,0 s / 20 s | 0,0294 / 0,00286 / 0,0231 |
| S <= 20% | 0,0294 / 0,0073 / 0,0231 | 18% / 6,4 s / 8,4 s | 0,035 / 0,0087 / 0,0275 | 18% / 6,4 s / 8 s | 0,0294 / 0,00731 / 0,0231 |
| S <= 30% | 0,0294 / 0,0117 / 0,0231 | 28% / 5,1 s / 5,1 s | 0,035 / 0,0139 / 0,0275 | 28% / 5,1 s / 5 s | 0,0294 / 0,01168 / 0,0231 |

Stesso anello (sovraelongazione e assestamento identici al vecchio). Cambia solo "fuori bolla": un piano 0,5 gradi fuori livello spinge la pallina piu' forte (Kg maggiore), quindi ci vuole un po' di piu' a rientrare. Il "ritardo tollerato 303 ms" citato dal coordinatore non e' calcolato in questo script (e' del passo 3).

## 4. Zona morta del gioco e tetto dell'integrale

| | v2 (piena) | Originale (cava) |
|---|---|---|
| Zona morta (b/2)/kp, S <= 10% | **34 mm** (1 / 0,0294) | 29 mm |
| Tetto integrale ki*25 (S10 / S20 / S30) | 0,070 / 0,183 / 0,293 gradi | 0,085 / 0,218 / 0,348 gradi |
| kp*20 mm (comando proporzionale a 20 mm di errore) | 0,588 gradi | 0,70 gradi |
| Comando massimo a 20 mm (kp*20 + ki*25) | 0,66 / 0,77 / 0,88 gradi (tutti < 1 gradi) | 0,785 / 0,918 / 1,048 gradi (solo S30 > 1 gradi) |
| Errore minimo che fa partire il piano, (1 - ki*25)/kp (calcolato qui, ignora la banda 0,018 del servo e i ritardi) | 31,6 / 27,8 / 24,0 mm | 26,1 / 22,3 / 18,6 mm |

## 5. Gradino 20 mm per 30 s (sez. 4, servo 56 gr/s, Lcam 61 ms)

Formato: sovraelongazione, entra in +-2 mm dopo, ultimi 10 s picco-picco (periodo), errore medio. "--" = mai / non oscilla.

**Nuova (v2, piena, griglia scalata):**

| Configurazione | S <= 10% | S <= 20% | S <= 30% |
|---|---|---|---|
| gioco 2 gradi, come oggi | 0,0 mm, --, 0,0 mm, -20,0 | 0,0 mm, --, 0,0 mm, -20,0 | 0,0 mm, --, 0,0 mm, -20,0 |
| gioco 2 gradi compensato nel software | 1,7 mm, 1,1 s, 1,3 mm (3,7 s), +0,1 | 3,6 mm, 5,6 s, 1,3 mm (3,7 s), +0,0 | 5,5 mm, 3,7 s, 1,4 mm (3,7 s), +0,0 |
| senza gioco | 1,7 mm, 1,0 s, 1,2 mm (3,8 s), +0,1 | 3,5 mm, 5,5 s, 1,3 mm (3,8 s), +0,0 | 5,4 mm, 3,7 s, 1,4 mm (3,6 s), +0,0 |
| compensato, camera + 76 ms | 2,7 mm, 3,4 s, 1,4 mm (3,0 s), +0,2 | 4,8 mm, 4,0 s, 1,4 mm (2,9 s), +0,1 | 6,9 mm, 4,0 s, 1,5 mm (3,0 s), +0,1 |
| compensato + attrito servo roll (IPOTESI) | 0,0 mm, --, 0,0 mm, -20,0 | 0,0 mm, --, 0,0 mm, -20,0 | 0,0 mm, --, 0,0 mm, -20,0 |

**Vecchia (cava, dal report `PID_sizing_report_e0r0.md`, sez. 7.4):**

| Configurazione | S <= 10% | S <= 20% | S <= 30% |
|---|---|---|---|
| gioco 2 gradi, come oggi | 0,0 mm, --, 0,0 mm, -20,0 | 0,0 mm, --, 0,0 mm, -20,0 | 34,8 mm, mai, **ciclo limite 67,1 mm (3,6 s)**, -0,3 |
| gioco 2 gradi compensato nel software | 1,7 mm, 1,1 s, 1,1 mm (3,8 s), +0,2 | 3,6 mm, 3,6 s, 1,1 mm (3,8 s), +0,1 | 5,5 mm, 3,8 s, 1,2 mm (3,6 s), +0,0 |
| senza gioco | 1,6 mm, 1,0 s, 1,1 mm (3,8 s), +0,1 | 3,5 mm, 3,6 s, 1,1 mm (3,8 s), +0,0 | 5,4 mm, 3,7 s, 1,1 mm (3,6 s), +0,0 |
| compensato, camera + 76 ms | 2,7 mm, 1,6 s, 1,2 mm (2,9 s), +0,2 | 4,7 mm, 4,0 s, 1,1 mm (2,9 s), +0,0 | 6,8 mm, 4,0 s, 1,2 mm (3,0 s), +0,1 |
| compensato + attrito servo roll (IPOTESI) | 0,0 mm, --, 0,0 mm, -20,0 | 0,0 mm, --, 0,0 mm, -20,0 | 0,0 mm, --, 0,0 mm, -20,0 |

## 6. Lettura dei risultati

1. **Con il gioco di 2 gradi il PID non funziona neanche con la piena, e ora nessuno dei tre progetti parte.** La zona morta cresce (29 -> 34 mm) e il comando massimo a 20 mm (0,66 / 0,77 / 0,88 gradi) resta sotto 1 gradi. Il progetto S <= 30%, che con la cava sfondava il gioco (1,048 gradi) e finiva in ciclo limite da 67 mm, ora non parte: **non e' un miglioramento, e' un progetto che non parte piu' a 20 mm**. Con un gradino piu' grande (errore > circa 24 mm per S30, 28 mm per S20, 32 mm per S10, calcolo qui, non simulato) il piano parte e il ciclo limite tornerebbe. Da non prendere come "il gioco e' risolto".
2. **Compensato nel software (o senza gioco) il risultato e' praticamente quello vecchio**: sovraelongazione 1,7 / 3,6 / 5,5 mm (vecchio 1,7 / 3,6 / 5,5), entra in +-2 mm in 1,1 s per S10 (vecchio 1,1 s).
3. **Differenze reali ma piccole**: l'oscillazione residua picco-picco sale da 1,1-1,2 a 1,2-1,5 mm (circa +18%, coerente con banda del servo 0,018 gradi diviso kp piu' piccolo: 1/0,84); il periodo resta uguale entro 0,1 s.
4. **Tempi "entra in +-2 mm" instabili**: S20 compensato passa da 3,6 s a 5,6 s (stesso salto senza gioco: 3,6 -> 5,5 s) e S10 con camera +76 ms da 1,6 s a 3,4 s, mentre sovraelongazione, picco-picco e periodo cambiano poco. La metrica dipende da quando l'ultima uscita dalla banda di 2 mm (la coda dell'oscillazione residua, ora un po' piu' ampia) avviene: e' sensibile alla soglia. Causa non indagata oltre.
5. **Con attrito servo roll 2,6 gradi (IPOTESI) non si muove niente**: kp*20 = 0,59 gradi molto sotto 2,6.

## 7. Problemi e incertezze

- **Griglia non scalata**: trovata dal coordinatore dopo la prima esecuzione, corretta e rieseguito (vedi sez. 1). Con la griglia non scalata i tre progetti erano un anello diverso dal vecchio (kp 0,0325, ki 0,0038, kd 0,0250).
- `Lcam` = 61 ms e `dExtra` = 76 ms sono tarati sulla corsa vera con la cava e riusati con la piena: assumono che latenza della camera e ritardo "mancante" alle inversioni non dipendano dalla pallina (non verificato; la pallina da 20 mm potrebbe cambiare il tempo di rilevamento).
- `dsRoll` (2,6 gradi), la banda di distacco del roll 4,8 e il rotolamento 0,1 gradi vengono dalla pallina cava: **da rimisurare** con la piena. Un rotolamento diverso sposta direttamente la zona morta effettiva. Anche `b` = 2 gradi (misurato col telefono) non dipende dalla pallina, ma l'attrito del servo sotto il peso maggiore della sfera piena potrebbe cambiare (massa non nel modello minimo, decisione bloccata).
- La corsa del 02/12 resta con la cava: la replica con la piena non e' possibile ne' sensata. Il confronto con il log vale solo per la cava.
- Prove non fatte: gradino diverso da 20 mm, `bComp` diverso da `b`, rumore camera.
- File generati dalla simulazione (`slprj`, `modello_passo4.slxc`) cancellati a fine esecuzione; restano `.m`, `.slx` rigenerato, i due output.
