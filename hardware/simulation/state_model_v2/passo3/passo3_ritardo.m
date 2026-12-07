% v2 07/12: pallina piena 20 mm, J = 2/5 m r^2 (prima cava 2/3)
%% PASSO3_RITARDO  Ritardo e campionamento: quanto ritardo c'e' e cosa fa al PID
% Teoria e scelte: Modello_stato.md, Passo 3. F5: stima il ritardo dal log del 02/12, costruisce il
% modello discreto (camera a T = 48 ms, ritardo L), disegna la regione di stabilita' dei guadagni,
% sceglie i guadagni e li prova in Simulink (modello_passo3.slx, rigenerato e aperto).
%
% Variabili (un asse, angolo in gradi come src/control.py):
%   x [mm] pallina, r [mm] waypoint, theta [gradi] comando, Kg [mm/s^2 per grado] (passo 1, pallina piena v2; KgLog = pallina cava del log 02/12)
%   T [s]  periodo dei frame = passo del controllore
%   L [s]  ritardo totale dell'anello: dal frame che arriva al PC al momento in cui la pallina
%          comincia a reagire, vista nel frame successivo (camera + PC + seriale + PWM + servo)
%   kp, ki, kd come src/control.py: theta = kp*e + ki*sum(e*T) - kd*vf,  e = r - f
%   f, vf  posizione e velocita' filtrate (passa-basso EMA a fc = 4,5 Hz, src/vision.py)
%   rho    raggio spettrale = modulo del polo piu' lento in anello chiuso (stabile se < 1)

clear; close all; clc;
qui = fileparts(mfilename('fullpath'));  if isempty(qui), qui = pwd; end

%% 0. Parametri
g  = 9810;
KgLog = g*3/5*pi/180;            % [mm/s^2 per grado] pallina CAVA 14 mm della corsa del 02/12: SOLO per leggere il log (sezione 1)
Kg    = g*5/7*pi/180;            % [mm/s^2 per grado] pallina PIENA 20 mm poliestere (v2, 07/12): impianto, guadagni, stabilita', Simulink
T  = 0.048;                      % [s] periodo dei frame della corsa del 02/12 (test_log: media 48,9 ms)
fc = 4.5;                        % [Hz] lpf_cutoff_hz di config/system_config.json
w  = 2*pi*fc*T;  al = w/(1 + w);  be = 1 - al;   % filtro EMA: f_k = al*y_k + be*f_(k-1)
tProc = 0.0045;                  % [s] elaborazione sul PC, frame -> comando (test_log, 02/12)

%% 1. Stima del ritardo dal log del 02/12: risposta al primo comando
% Prima dell'armamento la pallina e' ferma; il primo comando inclina il roll di colpo a +6 gradi
% (trim +2): e' un test a gradino. Dopo un ritardo L la pallina deve seguire y = y0 + a/2 (t - L)^2.
fileLog = fullfile(qui, '..', '..', 'dati', 'closedloop_enrico_20261202_190233.csv');
if ~isfile(fileLog)   % nella repo del gruppo il log sta in docs/bench_data/
    fileLog = fullfile(qui, '..', '..', '..', '..', 'docs', 'bench_data', 'closedloop_enrico_20261202_190233.csv');
end
D  = readtable(fileLog);
i0 = find(D.uart_ack_rtt_ms >= 0, 1) - 1;       % l'ACK di un comando si legge al frame dopo
tI = D.t_s + D.t_total_pc_ms/1000;              % comando scritto sulla seriale
tC = D.t_s + D.t_capture_ms/1000;               % frame arrivato al PC
tI0 = tI(i0);
y0  = mean(D.y_raw_mm(tC < tI0 & tC > tI0 - 1));
sel = tC > tI0 - 0.3 & tC < tI0 + 0.40 & D.ball_found == 1;    % prima che agiscano i comandi successivi
t = tC(sel) - tI0;  Y = D.y_raw_mm(sel) - y0;
Lg = 0:0.001:0.3;  res = nan(size(Lg));  aF = res;
for n = 1:numel(Lg)
    phi = 0.5*max(0, t - Lg(n)).^2;
    if any(phi), aF(n) = (phi'*Y)/(phi'*phi);  res(n) = sum((Y - aF(n)*phi).^2); end
end
[~, nb] = min(res);  Lstep = Lg(nb);  aStep = aF(nb);
L = round((Lstep + tProc)*1000)/1000;            % ritardo dell'anello, arrotondato al ms
fprintf('1. Primo comando (gradino di roll a +6 gradi): ritardo comando -> pallina vista = %.0f ms (rms %.2f mm)\n', ...
    1000*Lstep, sqrt(res(nb)/numel(t)));
fprintf('   accelerazione %.0f mm/s^2 = %.1f gradi efficaci su 4 comandati (pallina cava: coerente)\n', aStep, aStep/KgLog);
fprintf('   ritardo dell''anello L = elaborazione + gradino = %.0f ms (= %.1f periodi T)\n\n', 1000*L, L/T);
assert(Lstep > 0.10 && Lstep < 0.13, 'stima del ritardo fuori dall''intervallo atteso: controllare il log');

%% 2. Modello discreto (DiCTAr L03b): ZOH a T con ritardo L
% Impianto x'' = Kg*theta(t - L). c2d con 'zoh' tratta esattamente anche la parte di ritardo
% che non e' un multiplo di T, aggiungendo stati.
P  = ss([0 1; 0 0], [0; Kg], [1 0], 0);
conRit = @(Lx) absorbDelay(c2d(ss(P.A, P.B, P.C, P.D, 'InputDelay',Lx), T, 'zoh'));
Pd = conRit(L);
[Np, Dp] = tfdata(tf(Pd), 'v');
fprintf('2. Impianto discreto con ritardo: %d stati (2 della pallina + %d del ritardo), poli %s\n\n', ...
    size(Pd.A,1), size(Pd.A,1) - 2, mat2str(pole(Pd).', 3));
% Controllore di src/control.py nel dominio z:
%   F(z) = al*z/(z - be)              filtro,   vf = (z - 1)/(T z) F y
%   integrale T*z/(z - 1) (somma di e*T),       e = r - F y
%   theta = Cr(z) r - Cy(z) y
%   Cy(z) = al*[kp*T*z(z-1) + ki*T^2*z^2 + kd*(z-1)^2] / (T (z - be)(z - 1))
% Polinomio caratteristico 1 + Pd*Cy = 0 (funzione polinomio in fondo). Con ki = 0 numeratore e
% denominatore di Cy hanno in comune (z - 1) e si semplifica: altrimenti resta un polo fittizio in z = 1.
den = T*conv([1 -be], [1 -1]);
polCL = @(kp,ki,kd) roots(polinomio(Np, Dp, al, be, T, kp, ki, kd));
Cy =@(kp,ki,kd) tf(al*(kp*T*[1 -1 0] + ki*T^2*[1 0 0] + kd*[1 -2 1]), den, T);
Cr = @(kp,ki) tf([kp + ki*T, -kp], [1 -1], T);
pr = polCL(0.08, 0.02, 0.07);                    % verifica: radici = poli di feedback(Pd, Cy)
assert(norm(sort(pr) - sort(pole(feedback(Pd, Cy(0.08,0.02,0.07))))) < 1e-6, 'polinomio caratteristico errato');

%% 3. Guadagni con il ritardo (DiCTAr L06: sintesi su requisiti transitori)
% Requisiti su un gradino di 20 mm: sovraelongazione <= 10%, assestamento al 5% il piu' breve possibile.
% Progetto su Lprog = 150 ms: i 121 ms vengono da una sola prova; il margine copre il jitter dei frame
% (p95 60 ms contro 48) e la rampa del servo. Poi si verifica con L = 121 ms.
%   a) PD (ki = 0): ricerca su griglia di kp e kd
%   b) ki: il piu' grande che tiene ancora la sovraelongazione <= 10%
Lprog = 0.150;  Smax = 10;  Pp = conRit(Lprog);
W = @(Pdx, kp, ki, kd) minreal(feedback(Pdx, Cy(kp,ki,kd))*Cr(kp,ki), 1e-6, false);   % r -> x
kpG = (0.005:0.0025:0.12)*(3/5)/(5/7);   % v2: griglia scalata con Kg (cava/piena), ritrova lo stesso anello del progetto vecchio
kdG = kpG;  migliore = [inf 0 0];
for kpx = kpG
    for kdx = kdG
        [S, ta] = transitorio(W(Pp, kpx, 0, kdx));
        if S <= Smax && ta < migliore(1), migliore = [ta kpx kdx]; end
    end
end
kpS = migliore(2);  kdS = migliore(3);
a = 0;  b = kpS;                                 % ki = kp (zero PI a 1 rad/s) e' gia' troppo
for it = 1:25, m = (a + b)/2; if transitorio(W(Pp, kpS, m, kdS)) <= Smax, a = m; else, b = m; end, end
scelto = struct('kp',kpS, 'ki',floor(a*1e4)/1e4, 'kd',kdS);
fprintf('3. Progetto con Lprog = %.0f ms (sovraelongazione <= %d%%, assestamento minimo):\n', 1000*Lprog, Smax);
fprintf('   PD  kp %.4f  kd %.4f -> assestamento al 5%% %.2f s\n', kpS, kdS, migliore(1));
fprintf('   PID kp %.4f  ki %.4f  kd %.4f (zero del PI a %.2f rad/s)\n\n', scelto.kp, scelto.ki, scelto.kd, scelto.ki/scelto.kp);

% Confronto con L = 121 ms (misurato): transitorio, piano fuori bolla di 0,5 gradi, ritardo massimo
provati = {'02/12 corsa vera', 0.18, 0.01, 0.12;  'e0r2 meno peggio', 0.08, 0, 0.07;
           'passo 2 (senza ritardo)', 0.109, 0.046, 0.046;  'scelto (passo 3)', scelto.kp, scelto.ki, scelto.kd};
epsEs = 0.5;                                     % [gradi] fuori bolla d'esempio, come al passo 2
fprintf('   Con L = %.0f ms:              Smax   t5%%    fuori bolla 0,5 gradi   regge fino a\n', 1000*L);
for n = 1:size(provati,1)
    [kpx, kix, kdx] = provati{n,2:4};
    [S, ta] = transitorio(W(Pd, kpx, kix, kdx));
    if isinf(S)
        fprintf('   %-24s INSTABILE', provati{n,1});
    else
        D = feedback(Pd, Cy(kpx, kix, kdx));      % eps -> x (disturbo all'ingresso, DiCTAr L04)
        [xe, te] = step(epsEs*D, 30);
        if kix == 0, txt = sprintf('resta %.1f mm', abs(xe(end)));
        else, k2 = find(abs(xe) > 2, 1, 'last');  txt = sprintf('< 2 mm dopo %.1f s', te(min(numel(te), max(1, k2 + 1))));
        end
        fprintf('   %-24s %4.0f%%  %4.1f s   %-21s', provati{n,1}, S, ta, txt);
    end
    fprintf('   %3.0f ms\n', 1000*ritardoMax(conRit, al, be, T, kpx, kix, kdx));
end
fprintf('   Errore di 20 mm -> comando kp*20 = %.2f gradi (gioco e attrito di primo distacco: 1-2,4 gradi)\n\n', 20*scelto.kp);
assert(max(abs(polCL(scelto.kp, scelto.ki, scelto.kd))) < 1, 'il PID scelto non e'' stabile con L misurato');

% Regione di stabilita' del PD (figura 2): |z| max = 1 al variare del ritardo
kpV = 0:0.002:0.20;  kdV = 0:0.002:0.15;
casiL = [0.100 L Lprog 0.231];                   % 231 ms = ritardo apparente alle inversioni (con il gioco)
mappa = cell(size(casiL));  kpMax = nan(size(casiL));
for c = 1:numel(casiL)
    [Nc, Dc] = tfdata(tf(conRit(casiL(c))), 'v');
    R = nan(numel(kdV), numel(kpV));
    for i = 1:numel(kdV)
        for j = 1:numel(kpV)
            R(i,j) = max(abs(roots(polinomio(Nc, Dc, al, be, T, kpV(j), 0, kdV(i)))));
        end
    end
    mappa{c} = R;  kpMax(c) = kpV(find(any(R < 1, 1), 1, 'last'));   % kp massimo stabile con il kd migliore
end
fprintf('   kp massimo stabile (PD, kd migliore): %s gradi/mm con L = %s ms\n', mat2str(kpMax, 3), mat2str(1000*casiL, 3));

%% 4. Simulink (architettura di DiCTAr L03b): ZOH della camera, controllore discreto, ritardo, pallina
mdl = 'modello_passo3';
if bdIsLoaded(mdl), close_system(mdl, 0); end
creaModello(mdl, fullfile(qui, [mdl '.slx']));
xRef = 20;  tGrad = 10*T;                        % gradino di 20 mm su un istante di campionamento
ris = cell(1, size(provati,1));  scarto = nan(1, size(provati,1));
for n = 1:size(provati,1)
    in = Simulink.SimulationInput(mdl);
    v  = {'Kg',Kg, 'T',T, 'L',L, 'al',al, 'be',be, 'xRef',xRef, 'tGrad',tGrad, ...
          'kp',provati{n,2}, 'ki',provati{n,3}, 'kd',provati{n,4}};
    for m = 1:2:numel(v), in = setVariable(in, v{m}, v{m+1}); end
    out = sim(in);
    ts = out.xk.time;  xs = out.xk.signals.values;
    % verifica: Simulink nei campioni = modello discreto  x = feedback(Pd, Cy)*Cr r
    W  = feedback(Pd, Cy(provati{n,2}, provati{n,3}, provati{n,4})) * Cr(provati{n,2}, provati{n,3});
    rk = xRef*(ts >= tGrad - 1e-9);
    xd = lsim(W, rk, ts);
    % il Transport Delay interpola sul passo di integrazione a ogni gradino dello ZOH (~0,5 ms di
    % ritardo in piu' con passo 1e-3): il residuo scala con FixedStep, che e' 1e-4 per stare sotto l'1%
    scarto(n) = max(abs(xd - xs))/max(abs(xd));
    assert(scarto(n) < 0.01, 'Simulink diverso dal modello discreto: scarto %.2g', scarto(n));
    ris{n} = struct('t',ts, 'x',xs, 'th',out.th.signals.values, 'tth',out.th.time);
end
fprintf('4. Simulink = modello discreto nei campioni (scarto max %.2f%% del segnale) per tutti i casi (L = %.0f ms, T = %.0f ms)\n', 100*max(scarto), 1000*L, 1000*T);
% Variabili per ripremere Run in Simulink: PID scelto
kp = scelto.kp;  ki = scelto.ki;  kd = scelto.kd;

%% 5. Figure
figure('Name','Passo 3: stima del ritardo', 'Position',[60 60 650 420]);
tt = linspace(min(t), max(t), 300);
plot(t, Y, 'ko', tt, 0.5*aStep*max(0, tt - Lstep).^2, 'b', 'LineWidth',1.3);  grid on;
xline(0, 'k--', 'comando');  xline(Lstep, 'b--', sprintf('L = %.0f ms', 1000*Lstep));
xlabel('t dal comando [s]');  ylabel('y - y_0 [mm]');  legend('frame (arrivo al PC)', 'a/2 (t-L)^2', 'Location','northwest');
title('Primo comando della corsa del 02/12');

figure('Name','Passo 3: regione di stabilita''', 'Position',[100 80 760 560]);
hold on;  colori = lines(numel(casiL));  h = gobjects(1, numel(casiL));
for c = 1:numel(casiL)
    [~, h(c)] = contour(kpV, kdV, mappa{c}, [1 1], 'LineWidth',2, 'LineColor',colori(c,:));
end
mk = {'mx','gs','c^','rp'};  hp = gobjects(1, size(provati,1));
for n = 1:size(provati,1)
    hp(n) = plot(provati{n,2}, provati{n,4}, mk{n}, 'MarkerSize',10, 'LineWidth',1.5);
end
grid on;  xlabel('k_p [gradi/mm]');  ylabel('k_d [gradi/(mm/s)]');
legend([h, hp], ...
    [arrayfun(@(c) sprintf('confine L = %.0f ms', 1000*casiL(c)), 1:numel(casiL), 'UniformOutput',false), provati(:,1)'], ...
    'Location','northeast');
title('PD (k_i = 0): stabile dentro ciascun confine, verso l''origine');

figure('Name','Passo 3: risposte con il ritardo', 'Position',[140 100 900 760]);
for n = 1:size(provati,1)
    subplot(4,1,n);  stairs(ris{n}.t, ris{n}.x, 'b', 'LineWidth',1.2);  hold on;
    plot([0 ris{n}.t(end)], [xRef xRef], 'k--');  grid on;  ylim([-20 60]);  ylabel('x [mm]');
    title(sprintf('%s: kp %.3f  ki %.3f  kd %.3f  (L = %.0f ms)', provati{n,:}, 1000*L));
end
xlabel('t [s]');

%% ------------------------------ FUNZIONI ------------------------------
function c = polinomio(Np, Dp, al, be, T, kp, ki, kd)
% polinomio caratteristico di 1 + Pd(z)*Cy(z) = 0 (Cy: controllore sul ramo della misura)
if ki == 0   % PD: (z - 1) semplificato
    c = conv(Dp, T*[1 -be]) + conv(Np, al*(kp*T*[1 0] + kd*[1 -1]));
else
    c = conv(Dp, T*conv([1 -be], [1 -1])) + conv(Np, al*(kp*T*[1 -1 0] + ki*T^2*[1 0 0] + kd*[1 -2 1]));
end
end

function Lmax = ritardoMax(conRit, al, be, T, kp, ki, kd)
% ritardo massimo con anello stabile (bisezione su L, risoluzione 1 ms)
instabile = @(Lx) max(abs(polCLL(conRit(Lx), al, be, T, kp, ki, kd))) >= 1;
a = 0;  b = 0.6;
if instabile(a), Lmax = 0; return; end
while b - a > 1e-3, m = (a + b)/2; if instabile(m), b = m; else, a = m; end, end
Lmax = a;
end

function z = polCLL(Pd, al, be, T, kp, ki, kd)
[N, D] = tfdata(tf(Pd), 'v');  z = roots(polinomio(N, D, al, be, T, kp, ki, kd));
end

function [S, ta] = transitorio(Wx)
% sovraelongazione [%] e assestamento al 5% [s] della risposta al gradino; Inf se instabile
if max(abs(pole(Wx))) >= 1, S = inf; ta = inf; return; end
info = stepinfo(Wx, 'SettlingTimeThreshold', 0.05);  S = info.Overshoot;  ta = info.SettlingTime;
end

function s = ternario(c, a, b), if c, s = a; else, s = b; end, end

function creaModello(mdl, fileMdl)
% r, x campionati (ZOH, camera) -> filtro EMA -> PID di control.py -> ritardo L -> Kg -> 1/s -> 1/s
if isfile(fileMdl), delete(fileMdl); end
new_system(mdl);
set_param(mdl, 'Solver','ode4', 'FixedStep','1e-4', 'StopTime','6');
b = @(tipo, nome, varargin) add_block(tipo, [mdl '/' nome], varargin{:});
l = @(da, a) add_line(mdl, da, a, 'autorouting','on');
b('simulink/Sources/Step', 'r', 'Time','tGrad', 'Before','0', 'After','xRef');
b('simulink/Discrete/Zero-Order Hold', 'camera', 'SampleTime','T');
b('simulink/Discrete/Zero-Order Hold', 'r campionato', 'SampleTime','T');
b('simulink/Discrete/Discrete Transfer Fcn', 'filtro EMA', 'Numerator','[al 0]', 'Denominator','[1 -be]', 'SampleTime','T');
b('simulink/Discrete/Discrete Transfer Fcn', 'velocita', 'Numerator','[1 -1]/T', 'Denominator','[1 0]', 'SampleTime','T');
b('simulink/Math Operations/Sum', 'errore', 'Inputs','+-');
b('simulink/Discrete/Discrete Transfer Fcn', 'somma e*T', 'Numerator','[T 0]', 'Denominator','[1 -1]', 'SampleTime','T');
b('simulink/Math Operations/Gain', 'kp', 'Gain','kp');
b('simulink/Math Operations/Gain', 'ki', 'Gain','ki');
b('simulink/Math Operations/Gain', 'kd', 'Gain','kd');
b('simulink/Math Operations/Sum', 'theta', 'Inputs','++-');
b('simulink/Continuous/Transport Delay', 'ritardo L', 'DelayTime','L', 'BufferSize','4096');
b('simulink/Math Operations/Gain', 'Kg', 'Gain','Kg');
b('simulink/Continuous/Integrator', 'v', 'InitialCondition','0');
b('simulink/Continuous/Integrator', 'x', 'InitialCondition','0');
b('simulink/Sinks/To Workspace', 'xk', 'VariableName','xk', 'SaveFormat','Structure With Time', 'SampleTime','T');
b('simulink/Sinks/To Workspace', 'th', 'VariableName','th', 'SaveFormat','Structure With Time', 'SampleTime','T');
b('simulink/Signal Routing/Mux', 'x e r', 'Inputs','2');
b('simulink/Sinks/Scope', 'Scope', 'NumInputPorts','2');
l('r/1', 'r campionato/1');       l('x/1', 'camera/1');
l('camera/1', 'filtro EMA/1');    l('filtro EMA/1', 'velocita/1');
l('r campionato/1', 'errore/1');  l('filtro EMA/1', 'errore/2');
l('errore/1', 'kp/1');            l('errore/1', 'somma e*T/1');   l('somma e*T/1', 'ki/1');  l('velocita/1', 'kd/1');
l('kp/1', 'theta/1');             l('ki/1', 'theta/2');           l('kd/1', 'theta/3');
l('theta/1', 'ritardo L/1');      l('ritardo L/1', 'Kg/1');       l('Kg/1', 'v/1');          l('v/1', 'x/1');
l('x/1', 'xk/1');                 l('theta/1', 'th/1');
l('x/1', 'x e r/1');              l('r/1', 'x e r/2');            l('x e r/1', 'Scope/1');   l('theta/1', 'Scope/2');
Simulink.BlockDiagram.arrangeSystem(mdl);
save_system(mdl, fileMdl);
if usejava('desktop'), open_system(mdl); end
end
