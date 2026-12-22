---
title: Design firmware ESP32 e strumento cursori — labirinto 2 DOF
date: 2026-11-10
tags:
  - university/vision-computador
  - entregable/firmware
status: approvato-10-11-implementato-non-provato
---

# Design firmware ESP32 e strumento cursori — e0r0

## 1. Scopo e perché

Serve la **prima versione del firmware definitivo** della ESP32 del labirinto, da usare come linea guida per il team: nel piano D1 il firmware è assegnato a Manuel, la visione e il PID a Lorenzo.

Uso immediato: labirinto montato, prova di meccanica e limiti di corsa comandata dal PC con due cursori. Uso futuro: lo stesso firmware riceve i comandi dalla pipeline webcam + PID in Python, **senza modifiche al protocollo**. Il PC parla sempre in µs grezzi o in gradi di inclinazione del piano. La conversione inclinazione → angoli servo → µs avviene **sulla ESP32** (decisione di Gano, 10/11): geometria e taratura restano con chi gestisce l'attuazione.

Dopo questo lavoro si aggiorna la simulazione MATLAB sulla geometria finale: è un lavoro separato, fuori da questo documento.

## 2. Obiettivi, non-obiettivi, anti-obiettivi

**Obiettivi**
1. Firmware ESP32 con due modalità di comando selezionabili dal PC: **servo** (µs per ciascun servo) e **inclinazione** (roll/pitch in gradi, cinematica inversa sulla ESP32).
2. Strumento Python con due cursori per comandare entrambe le modalità e leggere cosa la ESP32 ha applicato davvero.
3. Protocollo seriale testuale, semplice, riusabile tale e quale dalla futura pipeline visione/PID.
4. Comportamenti di sicurezza nel firmware: fermo all'accensione, limiti µs sempre attivi, limite di inclinazione, limitazione di velocità, watchdog, modalità inclinazione bloccata finché la taratura non è misurata.
5. Procedura di taratura e prova dei limiti, con rischi e criteri di stop.

**Non-obiettivi** (non fanno parte di questa versione)
- PID, visione, A*, waypoint: restano sul PC, lavoro futuro (Gantt D1: tracking 13/11–02/12, tuning PID 08/12–05/01).
- Aggiornamento della simulazione MATLAB: passo successivo.
- WiFi/Bluetooth, EEPROM, taratura modificabile a runtime: la taratura si cambia nelle costanti e si ricarica il firmware.
- Interfaccia grafica curata: Gano vuole una finestra spartana, che funzioni e si scriva in fretta.
- Protocollo binario, più client contemporanei, logging su file.

**Anti-obiettivi** (fallimento anche se "funziona")
- Il firmware muove i servi all'accensione, alla connessione della porta o senza un comando esplicito di abilitazione.
- Un comando, in qualunque modalità, porta un servo fuori dalla finestra µs configurata.
- La modalità inclinazione si può usare con una taratura non misurata.
- Costanti di geometria o taratura duplicate a mano tra PC e firmware: il PC legge la configurazione dalla ESP32.
- Un protocollo che la futura pipeline Python dovrà cambiare.

## 3. Vincoli e punto di partenza

**Hardware** (funzionante, confermato da Gano il 09/11)
- ESP32 DEVKIT V1 via USB, porta COM3, board `esp32:esp32:esp32doit-devkit-v1`, core Espressif 3.x (3.3.4 per gli sketch esistenti, **3.3.12** installato al 10/11; lo sketch esistente blocca le versioni < 3).
- Due TowerPro MG945. Segnali su **GPIO25** e **GPIO26** con 220 Ω in serie e pull-down 10 kΩ, schema `hardware/electrical/schematic_e0r1/`.
- Alimentazione servi Philips 5,5 V / 1,5 A con interruttore SW1 e GND comune. 1,5 A non copre due stalli (circa 1,2 A ciascuno da scheda TowerPro): un inceppamento meccanico può far cedere l'alimentazione.

**Codice esistente da riusare** (stesse scelte, già verificate)
- `Test_due_MG945/Test_due_MG945.ino` e `Diagnosi_MG945/Diagnosi_MG945.ino`: PWM hardware LEDC a 50 Hz / 16 bit con `ledcAttach`/`ledcWrite`/`ledcDetach`, conversione `dutyDaUs` con `static_assert`, arresto che stacca LEDC e porta i GPIO a LOW, timeout robusto al rollover di `millis()`.
- Arresto e watchdog **non tolgono potenza ai servi**: l'arresto fisico resta SW1.

**Meccanica stampata** (`../../output/Design_e1r0/`): snodo centrale semplice e0r1, staffe servo e0r0, collegamenti servo e0r1 (asta a due occhielli + perni con gioco 1,4 mm). I collegamenti sono perni con gioco, non snodi sferici: la cinematica ideale non vede il lasco.

## 4. Architettura

```
[oggi]   finestra cursori (Python) ─┐
                                    ├─ USB-seriale 115200 ─ ESP32: parser → modalità → (IK) → µs
[domani] visione + PID (Python) ────┘                         → limiti → rampa → LEDC 50 Hz → MG945 ×2
```

Indici dei servi in tutto il sistema: **servo 0 = lato X** (albero in pianta a +x), **servo 1 = lato Y** (a +y). L'associazione indice → GPIO è una costante del firmware da confermare al banco in modalità servo.

## 5. Protocollo seriale

115200 8N1, ASCII, una riga per comando terminata da `\n` (`\r` ignorato). Numeri con punto decimale. Le righe troppo lunghe o malformate vengono scartate con `ERR`.

| PC → ESP32 | Significato | Risposta |
|---|---|---|
| `?` | Richiesta configurazione | riga `CFG …` |
| `A` | Abilita: avvia il PWM partendo dal neutro di ciascun servo | `OK A` |
| `P` | Ferma: stacca il PWM, GPIO a LOW | `OK P` |
| `S <us0> <us1>` | Modalità servo: impulsi interi in µs | nessuna se valido; `ERR …` altrimenti |
| `T <roll> <pitch>` | Modalità inclinazione: gradi | nessuna se valido; `ERR …` altrimenti |

- La modalità è implicita nel tipo di comando: passare da `S` a `T` (o viceversa) è lecito, e il cambio di bersaglio passa comunque dalla rampa.
- `S`/`T` con il firmware fermo → `ERR` (comando ignorato, nessun movimento). `T` con taratura non misurata → `ERR`.
- **`A` avvia il watchdog quando abilita il PWM; poi solo un comando `S`/`T` valido e accettato lo rinfresca.**
- **Numero di sequenza facoltativo** (scelta mia, per misurare la latenza senza cambiare il protocollo in futuro): `S <us0> <us1> <seq>` e `T <roll> <pitch> <seq>`, con `seq` intero. Se presente, la ESP32 risponde `ACK <seq> <t_ms>` nel passo del ciclo in cui scrive per la prima volta su LEDC i µs derivati da quel comando (`t_ms` = `millis()` della scheda). Senza `seq` nessuna risposta, come sopra. Lo strumento cursori non lo usa; serve alla futura misura della latenza PC → impulso.
- Valori fuori finestra (µs) o oltre il limite di inclinazione: vengono **tagliati**, non rifiutati, e la telemetria lo segnala. Posa irraggiungibile dalla cinematica inversa: comando **rifiutato**, il bersaglio precedente resta valido, la telemetria lo segnala.

ESP32 → PC:
- All'avvio: una riga di benvenuto seguita da `CFG …`.
- `CFG`: versione firmware, per ciascun servo GPIO / neutro / min / max µs / µs per grado / verso, limite di inclinazione, rampa, watchdog, flag di taratura misurata. Contiene tutto ciò che serve al PC per impostare cursori e tasto Centro.
- `TEL`, circa 10 Hz mentre è abilitato: modalità, bersaglio richiesto, µs applicati ai due servi, angoli servo calcolati (modalità inclinazione), flag di taglio µs, taglio inclinazione, posa irraggiungibile, watchdog scattato.
- `OK …` / `ERR <motivo>` per gli eventi.

Il formato esatto dei campi di `CFG`/`TEL` è a scelta del costruttore. Devono però essere righe `chiave=valore` separate da spazi, facili da leggere a occhio e da analizzare in Python.

## 6. Comportamento del firmware

**Stati:** FERMO (nessun impulso, GPIO LOW) e ABILITATO. All'accensione, dopo un errore LEDC e dopo `P`, il firmware è FERMO.

**Ciclo a 50 Hz** (allineato al periodo PWM, senza `delay` bloccanti), a ogni passo:
1. Bersaglio in µs: in modalità servo arriva direttamente dal comando; in modalità inclinazione viene calcolato con taglio a ±`TILT_MAX`, cinematica inversa (θ0, θ1) e conversione in µs.
2. Taglio alla finestra `[MIN_US_i, MAX_US_i]` di ciascun servo, **sempre**, in entrambe le modalità.
3. Rampa: lo scostamento dai µs applicati al passo precedente è limitato a `RAMPA_US_PER_PASSO`. La rampa agisce sui µs dei singoli servi; con comandi a 20 Hz lo scostamento dal percorso ideale di inclinazione è trascurabile.
4. `ledcWrite`. Un errore porta a FERMO e scrive `ERR`.

**Abilitazione:** `A` collega LEDC e parte dal **neutro** di ciascun servo. Il servo può scattare dalla posizione in cui si trova al neutro: nota da riportare nella procedura, come già fanno gli sketch esistenti.

**Watchdog:** se da ABILITATO non arriva un `S`/`T` valido per **500 ms** (valore del piano D1), il bersaglio diventa il neutro, raggiunto attraverso la rampa. Il firmware resta ABILITATO e lo segnala. Riprende al primo comando valido.

**Conversione angolo → µs** per il servo i:
`µs_i = NEUTRO_US_i + VERSO_i · US_PER_GRADO_i · θ_i[°]`

`NEUTRO_US_i` è il valore che mette il piano in bolla, cioè θ_i = 0 (braccetto orizzontale). `VERSO_i` vale ±1.

**Cinematica inversa** (forma chiusa, da `../Collegamenti_servo_e0r1/verifica_cinematica.py`, funzione `geometry`, variante approvata e stampata `z_upper=36`, `length=57`). Riferimento in mm: origine a metà tra gli assi dello snodo, z verso l'alto. roll = α attorno a x, pitch = β attorno a y, `R = Ry(β)·Rx(α)`.
- Asse dello snodo inferiore (pitch) a z = −18; centro dell'asse superiore `C = (0,0,−18) + Ry(β)·(0,0,36)`.
- Versori in pianta: u0 = (1,0,0) per il servo X, u1 = (0,1,0) per il servo Y.
- Attacco sul piano: `B_i = C + R·(100·u_i + (0,0,18))`; al neutro z = 36, cioè 10 mm sotto il piano.
- Albero servo: `S_i = 80·u_i + (0,0,−21)`; braccetto r = 20; asta L = 57.
- `δ = B_i − S_i`, `a = 2r·(δ·u_i)`, `b = 2r·δ_z`, `c = |δ|² + r² − L²`
- Se `|c| > √(a²+b²)` la posa è irraggiungibile; altrimenti `θ_i = atan2(b, a) − acos(c / √(a²+b²))`.
- θ_i = 0 con braccetto orizzontale verso l'esterno (+u_i), θ_i > 0 con punta verso l'alto. Al neutro θ = 0 esatto.

Valori di controllo dalla stessa geometria (`verifica_cinematica.json`, variante): a ±6° del piano la corsa massima del servo è 30,9° (X) / 31,5° (Y); a ±8° è 42,4° / 44,1°; a ±10° è 56,0° / 62,2°, con trasmissione minima 0,36 (meccanismo vicino al punto morto). Segni attesi dalla convenzione: **roll > 0 alza il bordo dal lato del servo Y; pitch > 0 abbassa il bordo dal lato del servo X.**

Questi parametri sono **provvisori**: vanno riconciliati con la simulazione MATLAB aggiornata e con le quote del montaggio reale, poi riscritti nelle costanti. Riguardano soprattutto le posizioni in pianta 80/100 mm e gli offset in z.

**Blocco della taratura:** costante `TARATURA_MISURATA = false` finché Gano non ha misurato neutro, µs/grado e verso di entrambi i servi. Con `false` il comando `T` è rifiutato.

**Costanti, tutte in un unico blocco in testa al file** (valori iniziali = scelta mia, da sostituire con le misure):

| Costante | Iniziale | Origine del valore definitivo |
|---|---|---|
| `GPIO_SERVO[2]` | {25, 26} | conferma al banco di quale servo è X |
| `NEUTRO_US[2]` | 1500 | passo 1 della procedura |
| `MIN_US[2]` / `MAX_US[2]` | 1000 / 2000 | passo 3, con margine |
| `US_PER_GRADO[2]` | 10,0 (segnaposto) | passo 2 |
| `VERSO[2]` | +1 | passo 2 |
| `TILT_MAX_DEG` | 6,0 | passo 4; il piano D1 chiede ±15°, la geometria attuale arriva a circa ±7–8° |
| `RAMPA_US_PER_PASSO` | 10 (= 500 µs/s) | prudente per i test; **da rivedere prima del PID**, perché è un ritardo che il controllo vede |
| `WATCHDOG_MS` | 500 | piano D1 |
| `TARATURA_MISURATA` | false | true dopo il passo 2 |

## 7. Strumento cursori (Python)

Python 3.10 di sistema, `tkinter` incluso, `pyserial` da installare (`python -m pip install pyserial`). Un solo file eseguibile con `python Cursori_labirinto.py` e porta opzionale come argomento (default COM3).

- **Finestra:** campo porta; tasti Connetti, Abilita, Stop, Centro; scelta Servo/Inclinazione; due cursori; riga di telemetria con µs applicati, angoli e flag; poche righe con gli ultimi `OK`/`ERR`.
- **Connessione:** l'apertura della porta resetta la DEVKIT (DTR/RTS). Attendere il riavvio, inviare `?`, leggere `CFG`.
- **Cursori in modalità servo:** in µs, intervallo `[MIN_US_i, MAX_US_i]` da `CFG`, passo 1 µs. Centro = `NEUTRO_US_i`.
- **Cursori in modalità inclinazione:** ±10° con passo 0,1°, più ampio del limite firmware, così il taglio è visibile in telemetria. Centro = 0/0. Se `CFG` dice taratura non misurata, la modalità è disattivata.
- **Cambio modalità:** i cursori tornano al centro della nuova modalità.
- **Invio:** finché è abilitato, invia `S` o `T` con i valori correnti circa ogni 50 ms. È il "battito" che tiene vivo il watchdog. Ciclo con `after()` di tkinter e lettura non bloccante della seriale, senza thread.
- **Stop:** tasto Stop, Spazio o Esc inviano `P`. Chiudere la finestra invia `P` prima di chiudere la porta.

## 8. Taratura e prova dei limiti (procedura per Gano)

**Rischi:** dita tra piano e base o tra braccetto e asta; inceppamento del cinematismo → servo in stallo, riscaldamento, cedimento dell'alimentatore da 1,5 A; rottura di perni o pezzi in PLA; scatto verso il neutro all'abilitazione.

**Condizioni iniziali:** SW1 aperto (servi spenti), ESP32 via USB, finestra connessa con `CFG` letto, cursori al centro, mani fuori dal piano. Labirinto senza pallina.

**Arresto:** SW1 per l'arresto fisico. Stop/Spazio fermano solo gli impulsi.

**Criteri di stop immediato:** ronzio di stallo per più di 1–2 s, servo o cavi caldi, protezione o calo dell'alimentatore, flessione o impuntamento visibile, asta quasi allineata al braccetto (punto morto), qualunque scricchiolio o crepa.

1. **Neutro.** Chiudere SW1, Abilita, modalità servo. Muovere un cursore per volta a piccoli passi fino al piano in bolla (livella o inclinometro del telefono su due assi). Annotare `NEUTRO_US` di X e Y. Verificare quale GPIO muove il servo X.
2. **µs/grado e verso.** SW1 aperto. Per un servo alla volta togliere il fermo in filo sul perno del braccetto, sfilare l'asta e sostenere il piano in bolla con uno spessore. SW1 chiuso: misurare con goniometro l'angolo del braccetto a `NEUTRO_US` e a ±200 µs circa. Ricavare `US_PER_GRADO` e `VERSO` (θ > 0 = punta verso l'alto). Rimontare asta e fermo a SW1 aperto.
3. **Limiti meccanici.** Modalità servo, un servo per volta, passi piccoli da neutro verso ciascun lato, fermandosi al primo criterio di stop. Annotare i µs limite e scrivere `MIN_US`/`MAX_US` con un margine (proposta: circa 50 µs verso il neutro).
4. **Inclinazione.** Inserire le misure, `TARATURA_MISURATA = true`, ricaricare. Modalità inclinazione: controllare i segni (roll +3° alza il bordo lato Y, pitch +3° abbassa il bordo lato X) e la bolla a 0/0. Poi allargare `TILT_MAX_DEG` a passi e trovare il campo utile, da confrontare con la simulazione (±7–8°).

**Da registrare:** tabella con neutro, µs/grado, verso, min/max per servo, campo di inclinazione raggiunto, foto o video brevi delle prove.

## 9. Verifica e definizione di fatto

Lato agente:
- Il firmware compila con arduino-cli per `esp32:esp32:esp32doit-devkit-v1`, core 3.3.4; `static_assert` di conversione PWM e timeout superati.
- **Autoverifica della cinematica all'avvio:** il firmware confronta θ0, θ1 su alcune pose (neutro, ±6° singoli e combinati, una posa irraggiungibile) con valori di riferimento calcolati **indipendentemente** dalla funzione Python `geometry` citata sopra, tolleranza 0,01°. Se fallisce lo scrive e mantiene `T` rifiutato.
- Lo strumento Python si avvia e i suoi controlli di base (lettura di `CFG`/`TEL`, composizione dei comandi) passano senza hardware.
- Caricamento sulla scheda solo con l'ok di Gano.

Lato Gano: procedura del §8. Fino ad allora lo stato è **implementato, in attesa di verifica fisica**.

## 10. File

In `Entregable/work/firmware/`:
- `Labirinto_ESP32/Labirinto_ESP32.ino`: un solo file sketch (Arduino IDE richiede cartella e file con lo stesso nome).
- `Cursori_labirinto.py`: strumento cursori.
- Questo documento. A fine lavoro aggiornare la mappa in `Vision_computador/CONTEXT.md`.

Gli sketch `Test_due_MG945` e `Diagnosi_MG945` restano invariati.

**Consegna al team** (Gano, 10/11): niente repo GitHub né PlatformIO per ora. Non esiste codice firmware o seriale del team né un formato concordato da rispettare, quindi il §5 vale così com'è. Versione finale in `Entregable/output/Firmware_e0r0/` (niente zip, Gano 10/11; copia di lavoro in `work/firmware/`) con `Labirinto_ESP32/`, `Cursori_labirinto.py` e questo documento come guida (scelta mia: includere il documento).

## 11. Lasciato al costruttore

Organizzazione interna del codice; formato esatto dei campi `CFG`/`TEL` (nel rispetto del §5); parser; generazione dei valori di riferimento per l'autoverifica; disposizione dei widget; messaggi; commenti in italiano come negli sketch esistenti.

## 12. Punti aperti noti

- Geometria della cinematica inversa provvisoria fino all'aggiornamento MATLAB e al rilievo sul montaggio reale.
- Gioco dei perni (1,4 mm per giunto) non modellato: inclinazione reale e comandata possono differire di qualche decimo di grado.
- La latenza della catena (PWM a 50 Hz più la rampa) va rivista quando arriva il PID, rispetto al vincolo di ≤45 ms del piano D1.
- Il piano D1 assegna il firmware a Manuel: questo documento è la linea guida da condividere con lui.
