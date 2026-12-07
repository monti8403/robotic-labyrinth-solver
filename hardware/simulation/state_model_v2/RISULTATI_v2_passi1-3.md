# Risultati v2 (07/12) - passi 1-3 con la pallina piena 20 mm

Pallina nuova: sfera piena di poliestere, d = 20 mm (prima: cava 14 mm, guscio sottile). Fisica bloccata: rotolamento puro,
a = g sin(theta) / (1 + J/(m r^2)), J = 2/5 m r^2 -> K = 5/7 g (prima 3/5 g). Massa e raggio non entrano nel modello minimo.
Kg nuovo = 9810 * 5/7 * pi/180 = 122,3 mm/s^2 per grado (prima 102,7). Rapporto 25/21 = 1,190.
MATLAB R2026a in batch, un'esecuzione per script, output in `passoN\output_v2.txt`. Nessun errore, nessun aggiramento necessario (figure ok, `open_system` saltato da `usejava('desktop')`).

## Modifiche (numeri di riga dei file v2, dopo l'inserimento della riga di intestazione)

Riga 1 di ognuno dei tre script (nuova): `% v2 07/12: pallina piena 20 mm, J = 2/5 m r^2 (prima cava 2/3)`.

passo1\passo1_pallina.m
- riga 17: `cJ = 2/3` -> `cJ = 2/5`, commento "pallina piena 20 mm poliestere (v2, 07/12) ... (prima cava 2/3, guscio sottile)".
- riga 18: commento `= 3/5 g` -> `= 5/7 g`.
- riga 20 (fprintf): il confronto stampato era "pallina piena: g/(1+2/5)", ora coinciderebbe con K; scambiato in "pallina cava 14 mm di prima: g/(1+2/3)". Solo testo stampato.

passo2\passo2_pid.m
- riga 19: `cJ = 2/3` -> `cJ = 2/5`, commento "pallina piena 20 mm poliestere (v2, 07/12)" (toglie "pallina cava (IPOTESI del passo 1)"). `Kg = g/(1+cJ)*pi/180` invariata.

passo3\passo3_ritardo.m (trappola del log)
- riga 8 (commento variabili): aggiunto "pallina piena v2; KgLog = pallina cava del log 02/12".
- righe 21-22: una variabile diventa due.
  - `KgLog = g*3/5*pi/180` (cava, corsa del 02/12) -> solo lettura del log.
  - `Kg    = g*5/7*pi/180` (piena v2) -> impianto, guadagni, stabilita', Simulink.
- Assegnazione degli usi di Kg, riga per riga:

| Riga | Uso | Variabile | Perche' |
|---|---|---|---|
| 52 | `aStep/KgLog`: gradi efficaci della stima dal log | KgLog | il log e' della pallina cava |
| 59 | `P = ss(..., [0; Kg], ...)`: impianto del progetto | Kg | pallina piena |
| 149 | `setVariable(in,'Kg',Kg)`: blocco Gain "Kg" del Simulink | Kg | pallina piena |
| 246/258 (ora 249/261) | nome del blocco Simulink "Kg" | (etichetta) | letto da `Kg` del workspace |
| 57, 231 | commenti | - | invariati |

Nessun altro uso di Kg nello script (verificato con grep). La stima del ritardo (sezione 1) non usa Kg: usa solo posizione, tempi e una regressione su (t-L)^2, quindi non dipende dalla pallina.

## Passo 3 (eseguito per primo): output chiave (`passo3\output_v2.txt`)

Ritardo: L stimato = 116 ms (gradino) + 4,5 ms (PC) = **121 ms**, come prima (verifica passata, assert dentro 100-130 ms). Accelerazione dal log 359 mm/s^2 = 3,5 gradi efficaci su 4 comandati (con KgLog, coerente con la cava).

Progetto (Lprog = 150 ms, sovraelongazione <= 10%, assestamento al 5% minimo), cosi' come esce dallo script v2:

| | kp | ki | kd | Smax | t5% | regge fino a |
|---|---|---|---|---|---|---|
| PD (griglia script) | 0,0325 | - | 0,0250 | - | 1,10 s | - |
| PID (griglia script) | 0,0325 | 0,0038 | 0,0250 | 8% | 6,6 s | 282 ms |

Attesi da scalatura 0,84 dei vecchi (0,035 / 0,0034 / 0,0275): 0,0294 / 0,00286 / 0,0231, 303 ms.

### Discrepanza e causa (> 10%, indagata)

Lo script v2 da' kp +10,5%, kd +8%, ki +33% rispetto ai valori scalati, e 282 ms invece di 303. Non e' un errore del modello: la griglia di ricerca (`kpG = 0.005:0.0025:0.12`, `kdG = kpG`) e' in gradi/mm e **non** si scala con Kg. Il vecchio ottimo (0,035 / 0,0275) cadeva su un nodo della griglia; il nuovo ottimo scalato (0,0294 / 0,0231) no, e lo script prende il nodo vicino (0,0325 / 0,025), che ha guadagno d'anello Kg*kp piu' alto del 10,6% (3,98 contro 3,59). Anche ki ne risente (e' il massimo che rispetta 10% dato il kp/kd scelti).

Prova (due copie di lavoro in scratch, non nel progetto; il v2 resta come richiesto):
- A) script v2 con Kg = cava: riproduce l'originale al decimale: PD 0,035 / 0,0275 (1,15 s), PID 0,035 / 0,0034 / 0,0275, 8%, 6,0 s, regge 303 ms; kp max [0,172 0,136 0,102 0,054]; 02/12 instabile (regge 54 ms), M3 17% (regge 122 ms).
- B) script v2 con Kg piena ma griglia scalata x0,84: PD **0,0294 / 0,0231** (1,15 s), PID **0,0294 / 0,0028 / 0,0231**, 8%, 5,9 s, regge **303 ms**. Cioe' l'anello e' identico a quello vecchio, come previsto dall'invarianza (ki 0,0028 e' il floor a 4 decimali di 0,00286).

Scelta consigliata per il banco: la B (0,0294 / 0,0028 / 0,0231): e' esattamente il progetto gia' valutato prima, margine di ritardo 303 ms. La A-v2 (0,0325 / 0,0038 / 0,025) e' accettabile (8%, 282 ms) ma ha meno margine e non aggiunge nulla.

### Tabella kp massimo stabile (PD, kd migliore), con Kg piena

| L [ms] | 100 | 121 | 150 | 231 |
|---|---|---|---|---|
| kp max [gradi/mm] v2 | 0,144 | 0,114 | 0,086 | 0,046 |
| kp max originale | 0,172 | 0,136 | 0,102 | 0,054 |
| originale x 0,84 | 0,1445 | 0,114 | 0,0857 | 0,0454 |

Coincide (griglia 0,002).

### Guadagni gia' provati, con Kg piena, L = 121 ms

| Guadagni | kp / ki / kd | Esito v2 | Ritardo tollerato v2 | (originale cava) |
|---|---|---|---|---|
| 02/12 corsa vera | 0,18 / 0,01 / 0,12 | instabile | **41 ms** | instabile, 54 ms |
| M3 (e0r2 meno peggio) | 0,08 / 0 / 0,07 | **instabile** | **98 ms** | 17%, regge 122 ms |
| passo 2 (senza ritardo) | 0,109 / 0,046 / 0,046 | 65%, quasi oscillazione (t5% 1054 s) | 121 ms (al limite) | 58%, 7 s, 141 ms |
| scelto (script v2) | 0,0325 / 0,0038 / 0,025 | 8%, 6,6 s | 282 ms | 8%, 6,0 s, 303 ms |

Punto da sapere: **M3, che con la pallina cava era appena stabile (122 ms contro 121 misurati), con la piena e' instabile**: 98 ms di tolleranza contro 121 di ritardo. Non usarlo con la pallina nuova. Il caso "passo 2 senza ritardo" e' una riga ereditata (guadagni progettati per Kg cava, non riscalati): con la piena e' al limite di stabilita'.

Simulink = modello discreto nei campioni: scarto max 0,24% (soglia 1%), 4 casi.

## Passo 1 (`passo1\output_v2.txt`)

K = 7007 mm/s^2 per rad = **122,3 mm/s^2 per grado** (cava: 102,7). A 2 gradi la pallina percorre 100 mm in **0,90 s** (prima 0,98 s). Errore sin(theta) ~ theta a 6 gradi: 0,18%. Simulink = 1/2 K theta t^2: verifica passata.

## Passo 2 (`passo2\output_v2.txt`)

Kg = 122,3. Guadagni provati, senza ritardo (PD wn, zeta): 02/12: wn 4,69 zeta 1,56; M3: wn 3,13 zeta 1,37; e0r2 camera 50 ms: wn 3,13 zeta 1,95; tutti stabili e smorzati; errore da piano fuori bolla di 0,5 gradi: 2,8 mm (02/12), 6,2 mm (M3, invariato: eps0/kp non dipende da Kg).
Assegnamento dei poli (zeta 0,7, wn 3 rad/s, p 0,52): **kp 0,092 / ki 0,039 / kd 0,039** (prima 0,109 / 0,046 / 0,046; x0,84 torna). Simulink: solo P picco 40,0 mm (oscilla), PD con eps0 errore finale 6,25 mm, PID errore finale 0,01 mm; asserzioni passate.

## Avvertenze

- K nuovo e' un modello (rotolamento puro, sfera omogenea), non una misura. Controllo rapido al banco: piano a 2 gradi, pallina ferma, deve fare 100 mm in circa 0,9 s. Se fa sensibilmente di piu' o di meno (scivolamento, attrito di rotolamento, J reale diverso), K va corretto e i guadagni riscalati con lo stesso rapporto (guadagni proporzionali a 1/K).
- L = 121 ms e' stimato dal log della pallina cava; si assume indipendente dalla pallina (e' camera + PC + seriale + servo). Il gioco/attrito di primo distacco con una pallina piu' pesante (massa non misurata) puo' cambiare, e il modello minimo non lo vede.
- I file `.slxc` e le cartelle `slprj` generate da MATLAB sono stati tolti; i `.slx` sono rigenerati dagli script.

## Correzione successiva (sessione principale, 07/12)

Griglia di ricerca del passo 3 scalata con Kg: `kpG = (0.005:0.0025:0.12)*(3/5)/(5/7)` (riga 87). Rieseguito in batch: lo script v2 ora dà da solo **kp 0,0294 / ki 0,0028 / kd 0,0231**, sovraelongazione 8%, regge 303 ms; 02/12 regge 41 ms, M3 98 ms; kp max [0,144 0,114 0,086 0,046] a [100 121 150 231] ms. La discrepanza 0,0325/0,0038/0,025 sopra è superata.
