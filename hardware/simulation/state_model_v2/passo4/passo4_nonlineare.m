% v2 07/12: pallina piena 20 mm, J = 2/5 m r^2 (prima cava 2/3): Kg = 5/7 g (era 3/5 g). KgLog (cava) resta per replicare la corsa del 02/12.
%% PASSO4_NONLINEARE  Guadagni del passo 3 con saturazione, servo vero e gioco del piano (asse y, roll)
% Teoria e scelte: Modello_stato.md, Passo 4. F5 (circa 2 minuti): rigenera e apre modello_passo4.slx,
% lo tara sulla corsa del 02/12, poi prova i guadagni del passo 3 (e due varianti con piu' integrale)
% con il gioco del piano, con il gioco compensato nel software e senza gioco.
%
% Rispetto al passo 3 si aggiungono, tra il PID e la pallina:
%   taglio        comando limitato come in src/main.py: roll vero in [-6, +6] gradi, trim 2 -> [-6, +4] dal livello
%   compensazione (opzionale) aggiunge bComp/2 nel verso in cui sta andando il comando, per saltare il gioco
%   servo         corre verso il comando a velocita' massima w; parte solo se l'errore supera ds (attrito del servo)
%   gioco         il piano segue il servo solo a fine corsa del gioco b (blocco Backlash)
% Il ritardo si divide: Lact dopo il PID (PC + seriale + periodo PWM), Lcam prima della camera.
%
% Variabili nuove (gradi di piano, s):
%   satLo, satHi  limiti del comando rispetto al livello      w      velocita' massima del piano [gradi/s]
%   ds (dsOn)     errore del servo che lo fa partire           tauS   costante di tempo del servo in moto
%   b (gioco)     gioco del piano picco-picco                  bComp  gioco compensato nel software (0 = no)
%   Lact, Lcam    ritardi prima e dopo la pallina              intLim integral_limit di config [mm*s]

clear; close all; clc;
qui = fileparts(mfilename('fullpath'));  if isempty(qui), qui = pwd; end

%% 0. Parametri e fonti
g  = 9810;
KgLog = g*3/5*pi/180;            % [mm/s^2 per grado] pallina CAVA 14 mm (J = 2/3 m r^2): SOLO per replicare/tarare la corsa del 02/12 (sez. 1-2)
Kg    = g*5/7*pi/180;            % [mm/s^2 per grado] pallina PIENA 20 mm (J = 2/5 m r^2), ~122,3: progetti (sez. 3) e prove a gradino (sez. 4)
T  = 0.048;  fc = 4.5;  w0 = 2*pi*fc*T;  al = w0/(1 + w0);  be = 1 - al;   % camera e filtro (passo 3)
trim   = 2.0;                    % roll_trim_deg (config)
satLo  = -6;  satHi = 6 - trim;  % taglio del comando rispetto al livello (control.py + main.py)
intLim = 25;                     % integral_limit (config)
tPc    = 0.0045;                 % misurato: elaborazione sul PC (test_log)
Lact   = tPc + 0.0023 + 0.010;   % PC + meta' ACK seriale (misurato) + attesa media del periodo PWM (20 ms / 2)
wE0r2  = 282*0.2;                % IPOTESI e0r2: 282 gradi/s del servo a vuoto x 0,2 gradi di piano per grado di servo
tauS   = 0.010;                  % IPOTESI servo in moto quasi istantaneo
b      = 2;                      % misurato col telefono: gioco del piano 2 gradi picco-picco
dsRoll = 4.8 - b - 2*0.1;        % IPOTESI banda di distacco del roll 4,8 = gioco + attrito del servo + 2 x rotolamento 0,1
                                 % v2: il rotolamento 0,1 gradi era misurato con la pallina CAVA 14 mm: DA RIMISURARE con la piena 20 mm (4,8 e dsRoll invariati)
dsOff  = 1*1.80/100;            % banda morta dichiarata 1 us (TowerPro) x 1,80 gradi di piano ogni 100 us: il servo si ferma qui
% Non modellati (D2): resistenza al rotolamento della pallina (0,1 gradi, piccola rispetto al gioco),
% rumore della camera (0,1 mm), integrazione condizionata di control.py (conta solo in saturazione).

%% 1. Corsa del 02/12, asse y: primo gradino e inversioni (bersagli della taratura)
fileLog = fullfile(qui, '..', '..', 'dati', 'closedloop_enrico_20261202_190233.csv');
if ~isfile(fileLog)   % nella repo del gruppo il log sta in docs/bench_data/
    fileLog = fullfile(qui, '..', '..', '..', '..', 'docs', 'bench_data', 'closedloop_enrico_20261202_190233.csv');
end
D  = readtable(fileLog);
i0 = find(D.uart_ack_rtt_ms >= 0, 1) - 1;                 % primo comando (ACK al frame dopo)
fin = i0 + find(D.ball_found(i0:end) == 0, 1) - 2;        % ultimo frame con la pallina
ii = i0:fin;
tW0  = D.t_s(i0) + D.t_total_pc_ms(i0)/1000;              % primo comando scritto
vera.tC  = D.t_s(ii) + D.t_capture_ms(ii)/1000 - tW0;     % frame arrivati al PC
vera.tI  = D.t_s(ii) + D.t_total_pc_ms(ii)/1000 - tW0;    % comandi scritti
y0       = mean(D.y_raw_mm(D.t_s + D.t_capture_ms/1000 < tW0 & D.t_s > D.t_s(i0) - 1));
vera.x   = D.y_raw_mm(ii) - y0;
vera.cmd = D.roll_cmd_deg(ii) - trim;
xRefVera = D.wp_y_mm(i0) - y0;                            % waypoint all'armamento
[vera.L, vera.a] = gradino(vera.tC, vera.x, 0.4);
vera.inv = inversioni(vera.tI, vera.cmd, vera.tC, vera.x);
fprintf('1. Corsa del 02/12 (asse y, %.1f s fino alla pallina persa): primo gradino %.0f ms e %.0f mm/s^2, inversioni %s ms (media %.0f)\n\n', ...
    vera.tC(end), 1000*vera.L, vera.a, mat2str(round(1000*vera.inv)), 1000*mean(vera.inv));

%% 2. Modello Simulink e taratura di Lcam sul primo gradino, per diverse velocita' del servo
mdl = 'modello_passo4';
if bdIsLoaded(mdl), close_system(mdl, 0); end
creaModello(mdl, fullfile(qui, [mdl '.slx']));
base = {'T',T, 'al',al, 'be',be, 'satLo',satLo, 'satHi',satHi, 'intLim',intLim, ...
        'Lact',Lact, 'tauS',tauS, 'dsOff',dsOff};
simula = @(v) leggi(sim(impostaVar(Simulink.SimulationInput(mdl), [base v])), tPc);
veri = {'Kg',KgLog, 'kp',0.18, 'ki',0.01, 'kd',0.12, 'xRef',xRefVera, 'gioco',b, 'bComp',0, 'dsOn',dsOff};   % replica della corsa del 02/12: pallina CAVA
wV = [wE0r2 40 30 22];  LcamV = nan(size(wV));  replay = cell(size(wV));
fprintf('2. Taratura: per ogni velocita'' del servo, Lcam tale che il primo gradino venga %.0f ms come nella corsa\n', 1000*vera.L);
fprintf('   servo     Lcam    accel.        inversioni [ms]      scarto rms y (%.1f s)\n', vera.tC(end));
for k = 1:numel(wV)
    Lc = 0.06;
    for it = 1:4                                             % il ritardo del gradino cresce 1:1 con Lcam
        r = simula([veri, {'w',wV(k), 'Lcam',Lc, 'tFine',0.5}]);
        Lc = max(0, Lc + vera.L - gradino(r.tC, r.x, 0.4));
    end
    r = simula([veri, {'w',wV(k), 'Lcam',Lc, 'tFine',vera.tC(end) + 0.2}]);
    [Lm, am] = gradino(r.tC, r.x, 0.4);
    assert(abs(Lm - vera.L) < 0.003, 'taratura di Lcam non riuscita');
    LcamV(k) = Lc;  replay{k} = r;
    fprintf('   %2.0f gr/s  %3.0f ms  %3.0f mm/s^2   %-20s %5.1f mm\n', wV(k), 1000*Lc, am, ...
        mat2str(round(1000*inversioni(r.tI, r.cmd, r.tC, r.x))), sqrt(mean((interp1(r.tC, r.x, vera.tC) - vera.x).^2, 'omitnan')));
end
w = wV(1);  Lcam = LcamV(1);                                 % riferimento: servo e0r2, tutto il ritardo puro (prudente)
dExtra = mean(vera.inv) - mean(inversioni(replay{1}.tI, replay{1}.cmd, replay{1}.tC, replay{1}.x));
fprintf(['   Riferimento per le prove: servo %.0f gradi/s, Lcam %.0f ms (ritardo dell''anello come al passo 3).\n' ...
         '   Alle inversioni il modello reagisce %.0f ms prima della corsa vera: si prova anche con quel ritardo in piu''.\n\n'], ...
    w, 1000*Lcam, 1000*dExtra);

%% 3. Progetti: passo 3 (sovraelongazione <= 10%) e due varianti che lasciano piu' integrale
P   = ss([0 1; 0 0], [0; Kg], [1 0], 0);                       % pallina piena (v2)
Pd  = @(Lx) absorbDelay(c2d(ss(P.A, P.B, P.C, P.D, 'InputDelay', Lx), T, 'zoh'));
PdLog = @(Lx) absorbDelay(c2d(ss([0 1; 0 0], [0; KgLog], [1 0], 0, 'InputDelay', Lx), T, 'zoh'));   % solo per il controllo sul passo 3 vecchio
Smax = [10 20 30];  prog = nan(numel(Smax), 3);
fprintf('3. Progetti (modello lineare del passo 3, progetto su 150 ms) e cosa danno con L = 121 ms senza gioco:\n');
fprintf('   progetto    kp / ki / kd                sovraelong.  assest. 5%%   fuori bolla 0,5 gradi < 2 mm dopo\n');
for s = 1:numel(Smax)
    prog(s,:) = progetta(Smax(s), Pd(0.150), T, al, be, KgLog/Kg);
    [W, Dd] = anello(Pd(0.121), prog(s,:), T, al, be);
    [S, ta] = transitorio(W);  [xe, te] = step(0.5*Dd, 60);
    fprintf('   S <= %2d%%   %.4f / %.4f / %.4f    %4.0f%%      %5.1f s      %5.1f s\n', Smax(s), prog(s,:), S, ta, ...
        te(min(numel(te), find(abs(xe) > 2, 1, 'last') + 1)));
end
% controllo: con la pallina CAVA la stessa ricerca deve ridare il passo 3 originale (v2: con la piena i guadagni cambiano, atteso ~0,84x)
progLog = progetta(10, PdLog(0.150), T, al, be, 1);          % griglia originale (cava, scala 1)
assert(isequal(round(progLog*1e4), [350 34 275]), 'la ricerca non riproduce il passo 3 (pallina cava)');
fprintf('   Controllo: pallina cava (KgLog) S <= 10%%: %.4f / %.4f / %.4f = passo 3 originale; piena (Kg): %.4f / %.4f / %.4f, rapporto %.3f / %.3f / %.3f\n', ...
    progLog, prog(1,:), prog(1,:)./progLog);
fprintf('   Zona morta del gioco: errore sotto cui il piano non si muove = (b/2)/kp = %.0f mm; l''integrale aggiunge al massimo ki*%d = %s gradi\n\n', ...
    (b/2)/prog(1,1), intLim, mat2str(round(prog(:,2)'*intLim, 3)));

%% 4. Gradino di 20 mm per 30 s: gioco com'e', gioco compensato nel software, senza gioco
xRef = 20;  tFine = 30;
%       configurazione                                     gioco  compensato  attrito servo  ritardo in piu'
conf = {'gioco 2 gradi, come oggi',                           b,     0,          dsOff,         0;
        'gioco 2 gradi compensato nel software',              b,     b,          dsOff,         0;
        'senza gioco',                                        0,     0,          dsOff,         0;
        sprintf('compensato, camera + %.0f ms (inversioni vere)', 1000*dExtra), b, b, dsOff,  dExtra;
        'compensato + attrito del servo roll (IPOTESI)',      b,     b,          dsRoll,        0};
fprintf('4. Gradino di %d mm (servo %.0f gradi/s, Lcam %.0f ms). Sovraelongazione, entro +-2 mm dopo, ultimi 10 s: picco-picco, periodo, errore medio\n', ...
    xRef, w, 1000*Lcam);
ris = cell(numel(Smax), size(conf,1));
for c = 1:size(conf,1)
    fprintf('   %s\n', conf{c,1});
    for s = 1:numel(Smax)
        r = simula({'Kg',Kg, 'kp',prog(s,1), 'ki',prog(s,2), 'kd',prog(s,3), 'xRef',xRef, 'w',w, 'Lcam',Lcam + conf{c,5}, ...
                    'gioco',conf{c,2}, 'bComp',conf{c,3}, 'dsOn',max(conf{c,4}, dsOff), 'tFine',tFine});
        ris{s,c} = r;  m = metriche(r.t, r.xv, xRef);
        fprintf('     S <= %2d%%: %5.1f mm, %6s, %5.1f mm, %6s, %+5.1f mm\n', Smax(s), m.sovr, testo(m.t2, '%.1f s'), ...
            m.pp, testo(m.per, '%.1f s'), m.em);
    end
end
% Variabili per ripremere Run in Simulink: passo 3, gioco compensato
kp = prog(1,1);  ki = prog(1,2);  kd = prog(1,3);  gioco = b;  bComp = b;  dsOn = dsOff;

%% 5. Figure
figure('Name','Passo 4: corsa del 02/12 rifatta dal modello', 'Position',[60 60 820 460]);
plot(vera.tC, vera.x, 'ko', 'MarkerSize',5);  hold on;  grid on;
for k = [1 3], stairs(replay{k}.tC, replay{k}.x, 'LineWidth',1.3); end
yline(xRefVera, 'k--');  xlim([0 vera.tC(end) + 0.1]);
xlabel('t dal primo comando [s]');  ylabel('y - y_0 [mm]');
legend([{'corsa vera'}, arrayfun(@(k) sprintf('modello: servo %.0f gradi/s, camera %.0f ms', wV(k), 1000*LcamV(k)), [1 3], ...
    'UniformOutput',false)], 'Location','northwest');
title('Guadagni del 02/12 (0,18 / 0,01 / 0,12): frame veri e frame del modello');

figure('Name','Passo 4: gradino di 20 mm', 'Position',[100 60 900 820]);
for c = 1:size(conf,1)
    subplot(size(conf,1), 1, c);  hold on;  grid on;
    for s = 1:numel(Smax), plot(ris{s,c}.t, ris{s,c}.xv, 'LineWidth',1.2); end
    yline(xRef, 'k--');  ylim([-5 35]);  xlim([0 tFine]);  ylabel('x [mm]');  title(conf{c,1});
    legend(arrayfun(@(s) sprintf('S <= %d%%', s), Smax, 'UniformOutput',false), 'Location','southeast');
end
xlabel('t [s]');

%% ------------------------------ FUNZIONI ------------------------------
function in = impostaVar(in, v)
for k = 1:2:numel(v), in = setVariable(in, v{k}, v{k+1}); end
end

function r = leggi(out, tPc)
% tempi dal primo comando scritto (tPc dopo il primo frame), come per la corsa vera:
% frame arrivati al PC, comandi scritti, posizione vera della pallina
r.tC = out.frame.time - tPc;  r.x = out.frame.signals.values;
r.tI = out.frame.time;        r.cmd = out.cmd.signals.values;
r.t  = out.xv.time - tPc;     r.xv = out.xv.signals.values;
end

function [L, a] = gradino(tC, x, tMax)
% ritardo L e accelerazione a della parabola x = a/2 (t - L)^2 sui frame tra 0 e tMax (come il passo 3)
sel = tC >= 0 & tC < tMax;  t = tC(sel);  X = x(sel);  best = [inf 0 0];
for Lx = 0:0.001:0.3
    phi = 0.5*max(0, t - Lx).^2;
    if ~any(phi), continue; end
    ax = (phi'*X)/(phi'*phi);  res = sum((X - ax*phi).^2);
    if res < best(1), best = [res Lx ax]; end
end
L = best(2);  a = best(3);
end

function d = inversioni(tI, cmd, tC, x)
% come e0r2: dal comando che cambia segno (oltre 1 grado) all'estremo della velocita' nei frame
vel = diff(x)./diff(tC);  tV = (tC(1:end-1) + tC(2:end))/2;  d = [];
for z = find(cmd(1:end-1).*cmd(2:end) < 0 & abs(cmd(1:end-1) - cmd(2:end)) > 1)'
    tz = tI(z) + (tI(z+1) - tI(z))*cmd(z)/(cmd(z) - cmd(z+1));
    k = find(tV > tz & tV < tz + 0.4);
    if numel(k) < 3, continue; end
    [~, j] = max(sign(cmd(z))*vel(k));
    if j > 1 && j < numel(k), d(end+1) = tV(k(j)) - tz; end %#ok<AGROW>
end
end

function m = metriche(t, x, xRef)
% sovraelongazione [mm]; t2: da quando la pallina resta entro +-2 mm (NaN se mai);
% negli ultimi 10 s: picco-picco, periodo (attraversamenti della media), errore medio
m.sovr = max(0, max(x) - xRef);
fuori = find(abs(x - xRef) > 2, 1, 'last');
m.t2 = NaN;  if isempty(fuori), m.t2 = 0; elseif fuori < numel(t), m.t2 = t(fuori + 1); end
sel = t >= t(end) - 10;  xc = x(sel);  tc = t(sel);
m.pp = max(xc) - min(xc);  m.em = mean(xc) - xRef;
s = sign(xc - mean(xc));  up = tc(find(s(1:end-1) < 0 & s(2:end) > 0) + 1);
m.per = NaN;  if m.pp > 0.5 && numel(up) >= 2, m.per = mean(diff(up)); end
end

function s = testo(v, f), if isnan(v), s = '--'; else, s = sprintf(f, v); end, end

function [W, Dd] = anello(Pdx, gn, T, al, be)
% modello lineare del passo 3: W = r -> x, Dd = piano fuori bolla -> x (disturbo all'ingresso)
kp = gn(1);  ki = gn(2);  kd = gn(3);
Cy = tf(al*(kp*T*[1 -1 0] + ki*T^2*[1 0 0] + kd*[1 -2 1]), T*conv([1 -be], [1 -1]), T);
Cr = tf([kp + ki*T, -kp], [1 -1], T);
W  = minreal(feedback(Pdx, Cy)*Cr, 1e-6, false);  Dd = feedback(Pdx, Cy);
end

function gn = progetta(Smax, Pp, T, al, be, sc)
% stessa ricerca del passo 3: PD con sovraelongazione <= Smax e assestamento al 5% minimo, poi ki massimo
kpG = (0.005:0.0025:0.12)*sc;  best = [inf 0 0];   % v2: griglia scalata con Kg (sc = cava/piena = (3/5)/(5/7) = 0,84; sc = 1 per il controllo con la cava): ritrova lo stesso anello del progetto vecchio
for kp = kpG
    for kd = kpG
        [S, ta] = transitorio(anello(Pp, [kp 0 kd], T, al, be));
        if S <= Smax && ta < best(1), best = [ta kp kd]; end
    end
end
a = 0;  bb = best(2);
for it = 1:25
    m = (a + bb)/2;
    if transitorio(anello(Pp, [best(2) m best(3)], T, al, be)) <= Smax, a = m; else, bb = m; end
end
gn = [best(2), floor(a*1e4)/1e4, best(3)];
end

function [S, ta] = transitorio(Wx)
if max(abs(pole(Wx))) >= 1, S = inf; ta = inf; return; end
info = stepinfo(Wx, 'SettlingTimeThreshold', 0.05);  S = info.Overshoot;  ta = info.SettlingTime;
end

function creaModello(mdl, fileMdl)
% r -> PID discreto del passo 3 (integrale limitato) -> taglio -> compensazione del gioco -> ritardo Lact
% -> servo -> gioco -> pallina -> ritardo Lcam -> camera (ZOH) -> filtro
if isfile(fileMdl), delete(fileMdl); end
new_system(mdl);
set_param(mdl, 'Solver','ode4', 'FixedStep','1e-3', 'StopTime','tFine');
b = @(tipo, nome, varargin) add_block(tipo, [mdl '/' nome], varargin{:});
l = @(da, a) add_line(mdl, da, a, 'autorouting','on');
b('simulink/Sources/Constant', 'r', 'Value','xRef');
b('simulink/Continuous/Transport Delay', 'ritardo camera Lcam', 'DelayTime','Lcam', 'BufferSize','8192');
b('simulink/Discrete/Zero-Order Hold', 'camera', 'SampleTime','T');
b('simulink/Discrete/Discrete Transfer Fcn', 'filtro EMA', 'Numerator','[al 0]', 'Denominator','[1 -be]', 'SampleTime','T');
b('simulink/Discrete/Discrete Transfer Fcn', 'velocita', 'Numerator','[1 -1]/T', 'Denominator','[1 0]', 'SampleTime','T');
b('simulink/Math Operations/Sum', 'errore', 'Inputs','+-');
b('simulink/Discrete/Discrete-Time Integrator', 'somma e*T', 'IntegratorMethod','Integration: Backward Euler', ...
  'SampleTime','T', 'LimitOutput','on', 'UpperSaturationLimit','intLim', 'LowerSaturationLimit','-intLim');
b('simulink/Math Operations/Gain', 'kp', 'Gain','kp');
b('simulink/Math Operations/Gain', 'ki', 'Gain','ki');
b('simulink/Math Operations/Gain', 'kd', 'Gain','kd');
b('simulink/Math Operations/Sum', 'theta', 'Inputs','++-');
b('simulink/Discontinuities/Saturation', 'taglio', 'UpperLimit','satHi', 'LowerLimit','satLo');
% compensazione: verso del comando (relay con memoria: resta com'e' se il comando non cambia) x bComp/2
b('simulink/Discrete/Discrete Transfer Fcn', 'variazione comando', 'Numerator','[1 -1]', 'Denominator','[1 0]', 'SampleTime','T');
b('simulink/Discontinuities/Relay', 'verso', 'OnSwitchValue','1e-3', 'OffSwitchValue','-1e-3', ...
  'OnOutputValue','1', 'OffOutputValue','-1');
b('simulink/Math Operations/Gain', 'compensazione gioco', 'Gain','bComp/2');
b('simulink/Math Operations/Sum', 'comando al servo', 'Inputs','++');
b('simulink/Continuous/Transport Delay', 'ritardo PC+seriale+PWM Lact', 'DelayTime','Lact', 'BufferSize','8192');
% servo: velocita' = attivo * sat_w((comando - posizione)/tauS); attivo = relay su |errore| (parte a ds, si ferma a dsOff)
b('simulink/Math Operations/Sum', 'errore servo', 'Inputs','+-');
b('simulink/Math Operations/Abs', '|errore servo|');
b('simulink/Discontinuities/Relay', 'attrito servo', 'OnSwitchValue','dsOn', 'OffSwitchValue','dsOff', ...
  'OnOutputValue','1', 'OffOutputValue','0');
b('simulink/Math Operations/Gain', 'guadagno servo', 'Gain','1/tauS');
b('simulink/Discontinuities/Saturation', 'velocita max w', 'UpperLimit','w', 'LowerLimit','-w');
b('simulink/Math Operations/Product', 'servo attivo');
b('simulink/Continuous/Integrator', 'servo', 'InitialCondition','0');
b('simulink/Discontinuities/Backlash', 'gioco', 'BacklashWidth','gioco', 'InitialOutput','0');
b('simulink/Math Operations/Gain', 'Kg', 'Gain','Kg');
b('simulink/Continuous/Integrator', 'v', 'InitialCondition','0');
b('simulink/Continuous/Integrator', 'x', 'InitialCondition','0');
b('simulink/Sinks/To Workspace', 'frame', 'VariableName','frame', 'SaveFormat','Structure With Time', 'SampleTime','T');
b('simulink/Sinks/To Workspace', 'cmd', 'VariableName','cmd', 'SaveFormat','Structure With Time', 'SampleTime','T');
b('simulink/Sinks/To Workspace', 'xv', 'VariableName','xv', 'SaveFormat','Structure With Time', 'SampleTime','0.01');
b('simulink/Signal Routing/Mux', 'x e r', 'Inputs','2');
b('simulink/Signal Routing/Mux', 'comando e piano', 'Inputs','2');
b('simulink/Sinks/Scope', 'Scope', 'NumInputPorts','2');
l('x/1', 'ritardo camera Lcam/1');  l('ritardo camera Lcam/1', 'camera/1');  l('camera/1', 'filtro EMA/1');
l('filtro EMA/1', 'velocita/1');    l('r/1', 'errore/1');            l('filtro EMA/1', 'errore/2');
l('errore/1', 'kp/1');              l('errore/1', 'somma e*T/1');    l('somma e*T/1', 'ki/1');   l('velocita/1', 'kd/1');
l('kp/1', 'theta/1');               l('ki/1', 'theta/2');            l('kd/1', 'theta/3');
l('theta/1', 'taglio/1');
l('taglio/1', 'variazione comando/1');    l('variazione comando/1', 'verso/1');   l('verso/1', 'compensazione gioco/1');
l('taglio/1', 'comando al servo/1');      l('compensazione gioco/1', 'comando al servo/2');
l('comando al servo/1', 'ritardo PC+seriale+PWM Lact/1');
l('ritardo PC+seriale+PWM Lact/1', 'errore servo/1');                l('servo/1', 'errore servo/2');
l('errore servo/1', '|errore servo|/1');  l('|errore servo|/1', 'attrito servo/1');
l('errore servo/1', 'guadagno servo/1');  l('guadagno servo/1', 'velocita max w/1');
l('attrito servo/1', 'servo attivo/1');   l('velocita max w/1', 'servo attivo/2');   l('servo attivo/1', 'servo/1');
l('servo/1', 'gioco/1');            l('gioco/1', 'Kg/1');            l('Kg/1', 'v/1');           l('v/1', 'x/1');
l('camera/1', 'frame/1');           l('taglio/1', 'cmd/1');          l('x/1', 'xv/1');
l('x/1', 'x e r/1');                l('r/1', 'x e r/2');             l('x e r/1', 'Scope/1');
l('taglio/1', 'comando e piano/1'); l('gioco/1', 'comando e piano/2');   l('comando e piano/1', 'Scope/2');
Simulink.BlockDiagram.arrangeSystem(mdl);
save_system(mdl, fileMdl);
if usejava('desktop'), open_system(mdl); end
end
