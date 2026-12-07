%% PASSO5_BANCO0712  Banco del 07/12: replica delle due corse e PID (ki > 0) robusto al gioco e al ritardo
% F5 (circa 3-4 minuti). Usa simula_banco.m (simulazione discreta, N prove insieme), rigioca_controllo.m
% (porting di control.py sui log), rigioca_comandi.m e fit_ritardo.m (ritardo e Kg dai log).
% Risultati commentati: RISULTATI_passo5.md.
%
% Modello minimo per asse (come passo 4, ma riscritto a passo fisso per provare migliaia di casi):
%   frame ogni 48 ms (6% a 64 ms) -> rumore 0,2 mm, pallina persa a caso -> filtro e PID di src/ (esatti)
%   -> compensatore del gioco di control.py (esatto) -> ritardo puro L -> servo con stick-slip ds e velocita' w
%   -> gioco del piano b -> pallina x'' = Kg*(piano - livello), Kg = 5/7 g = 122,3 mm/s^2 per grado.
%
% Variabili (gradi di piano, mm, s):
%   L      ritardo puro dell'anello (camera + PC + seriale + PWM + servo lento)   b      gioco del piano [pitch; roll]
%   ds     errore del servo che lo fa partire (salto stick-slip)                   w      velocita' del servo
%   terr   livello vero - trim [pitch; roll]                                       thrr   attrito di rotolamento
%   izone, idead   integra solo con idead <= |e| < izone (modifica proposta; Inf e 0 = codice attuale)

clear; close all; clc;
qui = fileparts(mfilename('fullpath'));  if isempty(qui), qui = pwd; end
addpath(qui);
cart = fullfile(qui, '..', '..', 'dati', '2026-12-07');
if ~isfolder(cart), cart = fullfile(qui, '..', '..', '..', '..', 'docs', 'bench_data'); end   % nella repo del gruppo i CSV stanno in docs/bench_data
tg = [104.0; 98.5];  Kg = 9810*5/7*pi/180;

%% 0. Parametri del modello (ritarati in sez. 2) e configurazioni da provare
% gioco dalle rampe (banda inviata 2,8 pitch / 3,3 roll meno il salto stick-slip 0,2 / 0,4), ritardo dal rigioco (sez. 2),
% livello dai fit della sez. 2 (pitch ~0,0 col trim a -0,9; roll ~1,8 col trim a 2,0), rumore dalle finestre ferme
nom = struct('b',[2.6; 3.0], 'ds',[0.2; 0.4], 'w',56, 'L',150, 'terr',[0.9; -0.2], 'sig',0.1, 'pdrop',0.02, 'thrr',0.1, 'kH',[0; 0]);
% configurazione consigliata (A) e seconda scelta piu' prudente (B); #1 e #2 sono le corse di oggi
cfg = struct('nome',{}, 'kp',{}, 'ki',{}, 'kd',{}, 'il',{}, 'bc',{}, 'h',{}, 'izone',{}, 'idead',{});
cfg(1) = struct('nome','corsa #1', 'kp',0.035, 'ki',0,     'kd',0.0275, 'il',25,  'bc',[1.0;1.2], 'h',0.40, 'izone',Inf, 'idead',0);
cfg(2) = struct('nome','corsa #2', 'kp',0.050, 'ki',0.006, 'kd',0.038,  'il',200, 'bc',[1.4;1.6], 'h',0.35, 'izone',Inf, 'idead',0);
% A: con la modifica minima a control.py (integrale fermo entro +-5 mm); B: SENZA modifiche al codice
% bc = [backlash_pitch_deg; backlash_roll_deg]: A = banda misurata alle rampe (inviata 2,8 / 3,3) = gioco del modello + 0,2;
% B = gioco + 0,4 (senza la modifica una compensazione un po' piu' alta riduce la caccia)
cfg(3) = struct('nome','A (consigliata)',     'kp',0.025, 'ki',0.008, 'kd',0.025, 'il',200, 'bc',[2.8;3.2], 'h',0.20, 'izone',Inf, 'idead',5);
cfg(4) = struct('nome','B (senza modifica)',  'kp',0.025, 'ki',0.004, 'kd',0.025, 'il',400, 'bc',[3.0;3.4], 'h',0.20, 'izone',Inf, 'idead',0);

%% 1. Log del 07/12: il porting del controllo riproduce i comandi registrati?
f1 = fullfile(cart, 'closedloop_enrico_20261207_171330.csv');  f2 = fullfile(cart, 'closedloop_enrico_20261207_172313.csv');
D1 = readtable(f1);  D2 = readtable(f2);
for c = 1:2
    D = {D1, D2};  D = D{c};
    k = cfg(c);  [ro, pi_] = rigioca_controllo(D, struct('kp',k.kp,'ki',k.ki,'kd',k.kd,'il',k.il,'h',k.h,'bRoll',k.bc(2),'bPitch',k.bc(1)));
    pwm = D.t_uart_write_ms > 0.05;                % PWM armato: main.py scrive sulla seriale (~0,3 ms; spento: 0,00 ms, niente ACK)
    dev = max(abs([ro - D.roll_cmd_deg, pi_ - D.pitch_cmd_deg]), [], 2);
    fprintf('1. %s: PWM armato da t = %.1f a %.1f s; comandi rigiocati = registrati entro 0,02 gradi in %d righe su %d a PWM armato (scarti a t = %s)\n', ...
        k.nome, D.t_s(find(pwm, 1)), D.t_s(find(pwm, 1, 'last')), nnz(dev(pwm) <= 0.02), nnz(pwm), sprintf('%.1f ', D.t_s(pwm & dev > 0.02)));
end
fprintf(['   (gli scarti sono le righe di stop/ripresa del PWM, dove main.py chiama pid.reset). Nella #1 la "tenuta stabile"\n' ...
         '   a (+21, +35) mm dopo 70,7 s e'' a PWM spento; nella #2 i salti a +-6 prima di 6,6 s sono falsi rilevamenti\n' ...
         '   nell''angolo (4,5; 24,6) mm a servo disarmati.\n\n']);

%% 2. Kg e ritardo dai log (accelerazione vista contro comando) e taratura del modello col rigioco dei comandi
seg = {D1, 13.7, 29.8, '#1'; D2, 17.0, 37.4, '#2'};
fprintf('2. Accelerazione della pallina (parabola su 7 frame) = Kg*(comando ritardato - livello):\n');
[WW, BB, LA] = ndgrid([56 30], [0.4 0.8 1.2], [0.012 0.040 0.070 0.100]);   % varianti del rigioco
tauV = [];  laV = [];
for s = 1:2
    D = seg{s,1};  sel = D.t_s >= seg{s,2} & D.t_s <= seg{s,3};
    tA = D.t_s(sel) + D.t_capture_ms(sel)/1000;  tW = D.t_s + D.t_total_pc_ms/1000;
    i0 = find(sel, 1) - 60;  i1 = find(sel, 1, 'last');
    for ax = 1:2
        if ax == 1, x = D.x_raw_mm(sel); cm = D.pitch_cmd_deg(i0:i1); sg = -1; nm = 'x/pitch';
        else,       x = D.y_raw_mm(sel); cm = D.roll_cmd_deg(i0:i1);  sg = 1;  nm = 'y/roll '; end
        [tau, G, lv, R2] = fit_ritardo(tA, x, tW(i0:i1), cm, sg);
        % rigioco: stessi comandi nel modello (servo + gioco residuo + pallina), stesso stimatore
        Q = struct('La',LA(:)', 'Lcam',0.061, 'w',WW(:)', 'b',BB(:)', 'ds',0.4, 'sg',sg);
        a = rigioca_comandi(tW(i0:i1), cm, tA, Q);  rr = zeros(numel(WW), 2);
        for q = 1:numel(WW)
            [rr(q,1), rr(q,2)] = fit_ritardo(tA, cumtrapz(tA, cumtrapz(tA, a(:,q))), tW(i0:i1), cm, sg);
        end
        [~, q] = min(abs(rr(:,1) - tau)/0.03 + abs(rr(:,2) - G)/15);
        fprintf('   corsa %s %s: ritardo %3.0f ms (comando scritto -> frame), Kg %3.0f, livello %+.2f gradi, R2 %.2f | rigioco piu'' vicino: servo %2.0f gr/s, gioco residuo %.1f, PC->servo %3.0f ms (%3.0f ms, Kg %3.0f)\n', ...
            seg{s,4}, nm, 1000*tau, G, lv, R2, WW(q), BB(q), 1000*LA(q), 1000*rr(q,1), rr(q,2));
        tauV(end+1) = tau;  laV(end+1) = LA(q);  %#ok<SAGROW>
    end
end
fprintf(['   Lettura: Kg %.1f confermato. Ritardo efficace comando -> frame %.0f-%.0f ms; nel rigioco serve PC->servo %.0f-%.0f ms\n' ...
         '   (passo 4: 12 ms). Ritardo puro dell''anello adottato L = %d ms (camera 61 + PC 8 + PC->servo), provato da 110 a 190.\n\n'], ...
    Kg, 1000*min(tauV), 1000*max(tauV), 1000*min(laV), 1000*max(laV), nom.L);

%% 3. Replica delle due corse con il modello (stesse partenze dei log, solo PWM armato)
% varianti: L 150/190 ms, spostamento apparente del pitch 0 o +1,9 mm/grado (IPOTESI: omografia fissa, 11,2 mm a 6 gradi), lati del gioco +-
[sx, KHr, Lg] = ndgrid([-1 1], [0 1.9], [150 190]);  nR = numel(sx);
rep = {1, [47.5; 127.5], 30, D1, [40.4 70.6];       % #1 dopo l'ultimo failsafe fino allo stop del PWM
       2, [144.6; 131.2], 30, D2, [6.6 36.9]};      % #2 dall'armamento allo stop del PWM
fprintf('3. Replica (rms e periodo dell''errore dopo i primi 3 s; posizione media negli ultimi 10 s):\n');
R = cell(1, 2);
for c = 1:2
    k = cfg(rep{c,1});  D = rep{c,4};  w = rep{c,5};
    sel = D.t_s >= w(1) + 3 & D.t_s <= w(2) & D.ball_found == 1 & D.failsafe == 0;
    ex = D.x_raw_mm(sel) - tg(1);  ey = D.y_raw_mm(sel) - tg(2);  tt = D.t_s(sel);
    selC = D.t_s >= w(1) + 3 & D.t_s <= w(2);  sat = mean(abs([D.roll_cmd_deg(selC); D.pitch_cmd_deg(selC)]) >= 5.99);
    fprintf('   %s VERA:                       rms %5.1f / %5.1f mm, periodo %s / %s, comando a +-6: %3.0f%%\n', k.nome, rms(ex), rms(ey), ...
        testo(periodo(tt, ex), '%.1f s'), testo(periodo(tt, ey), '%.1f s'), 100*sat);
    P = modello(nom, k, 'L',Lg(:)', 'kH',[KHr(:)'; 0*KHr(:)'], 'side',[sx(:)'; -sx(:)'], 'x0',rep{c,2}, 'pdrop',0, 'tFine',rep{c,3});
    r = simula_banco(P);  R{c} = r;
    for j = 1:nR
        X = double(squeeze(r.x(:, j, :))) - tg;  C = double(squeeze(r.cmd(:, j, :)));  t = r.t;  s3 = t > 3;  s10 = t > t(end) - 10;
        fprintf('   %s modello L %3d kH %.1f lato %+d: rms %5.1f / %5.1f mm, periodo %s / %s, a +-6: %3.0f%% | ultimi 10 s: %+5.1f / %+5.1f mm, picco-picco %4.1f / %4.1f\n', ...
            k.nome, Lg(j), KHr(j), sx(j), rms(X(1,s3)), rms(X(2,s3)), testo(periodo(t(s3), X(1,s3)), '%.1f s'), testo(periodo(t(s3), X(2,s3)), '%.1f s'), ...
            100*mean(abs(C(:, s3)) >= 5.99, 'all'), mean(X(1,s10)), mean(X(2,s10)), max(X(1,s10)) - min(X(1,s10)), max(X(2,s10)) - min(X(2,s10)));
    end
end
fprintf('\n');

%% 4. Perche' la corsa #2 va in ciclo limite: si toglie un ingrediente alla volta (L 150 e 190)
var = {'#2 com''era',                 cfg(2), nom.b;
       '#2 con ki = 0',               setf(cfg(2), 'ki', 0), nom.b;
       '#2 senza gioco',              setf(cfg(2), 'bc', [0;0]), [0;0];
       '#2 gioco compensato esatto',  setf(cfg(2), 'bc', nom.b), nom.b;
       '#2 con kp, kd di #1',         setf(setf(cfg(2), 'kp', 0.035), 'kd', 0.0275), nom.b;
       '#2 con kp, kd della A',       setf(setf(cfg(2), 'kp', cfg(3).kp), 'kd', cfg(3).kd), nom.b};
fprintf('4. Corsa #2 dall''armamento, errore rms negli ultimi 20 s [x / y] e frame a +-6 gradi:\n');
[sx4, L4] = ndgrid([-1 1], [150 190]);
for v = 1:size(var, 1)
    P = modello(setfield(nom, 'b', var{v,3}), var{v,2}, 'L',L4(:)', 'side',[sx4(:)'; -sx4(:)'], 'x0',[144.6; 131.2], 'pdrop',0, 'tFine',40); %#ok<SFLD>
    r = simula_banco(P);  s20 = r.t > 20;  fprintf('   %-28s', var{v,1});
    for j = 1:numel(sx4)
        X = double(squeeze(r.x(:, j, s20))) - tg;  C = double(squeeze(r.cmd(:, j, s20)));
        fprintf(' | L %3d lato %+d: %4.1f / %4.1f mm, pp %5.1f, %2.0f%%', L4(j), sx4(j), rms(X(1,:)), rms(X(2,:)), max(max(X, [], 2) - min(X, [], 2)), 100*mean(abs(C(:)) >= 5.99));
    end
    fprintf('\n');
end
fprintf('\n');

%% 5. Verifica di robustezza: gradino di 50 mm da fermo, entrambi i lati del gioco, 80 s
% scenari: partenza (+40,-30) o (-40,+30) mm x lati del gioco x L 110/150/190 ms x gioco -0,4/0/+0,4
%          x livello (pitch +0,4/+0,9/+1,4; roll -0,7/-0,2/+0,3) x spostamento apparente pitch 0 / +1,9 mm/grado
%          x servo (56 gr/s, stick-slip 0,2/0,4) o (30 gr/s, stick-slip 0,4/0,6)
[ST, SD, LL, DB, TE, KH, SV] = ndgrid(1:2, 1:2, [110 150 190], [-0.4 0 0.4], 1:3, [0 1.9], 1:2);
st = [40 -40; -30 30];  sd = [1 -1; -1 1];  te = [0.4 0.9 1.4; -0.7 -0.2 0.3];  nS = numel(ST);
dsV = [0.2 0.4; 0.4 0.6];  wV = [56 30];  DS = dsV(SV(:)', :)';  WS = wV(SV);
fprintf('5. Robustezza (%d scenari per configurazione, criteri negli ultimi 20 s di 80 s: |e| <= 8 mm, picco-picco <= 5 mm, niente +-6):\n', nS);
fprintf('   configurazione        riusciti  |e| max: mediana / peggiore   picco-picco peggiore   tempo per +-8 mm: mediana / 90%%\n');
V = cell(1, numel(cfg));
for c = 1:numel(cfg)
    P = modello(nom, cfg(c), 'L',LL(:)', 'b',nom.b + DB(:)', 'terr',te(:, TE(:)'), 'ds',DS, 'w',WS(:)', ...
        'kH',[KH(:)'; 0*KH(:)'], 'side',sd(:, SD(:)'), 'x0',tg + st(:, ST(:)'), 'tFine',80);
    P.leggero = true;  r = simula_banco(P);
    m = criteri(r, tg);  V{c} = m;
    fprintf('   %-20s  %5.1f%%     %5.1f / %5.1f mm             %5.1f mm               %5.1f / %5.1f s\n', cfg(c).nome, 100*mean(m.ok), ...
        median(m.emax), max(m.emax), max(m.pp), median(m.t8, 'omitnan'), prctile_(m.t8, 90));
    if c >= 3
        fprintf('      peggiori: ');  [~, o] = sort(m.emax, 'descend');
        for j = o(1:3), fprintf('[L %d, gioco %+.1f, livello %+.1f/%+.1f, kH %.1f, servo %d: %.1f mm] ', LL(j), DB(j), te(1,TE(j)), te(2,TE(j)), KH(j), WS(j), m.emax(j)); end
        fprintf('\n');
    end
end

%% 6. Figure
figure('Name','Passo 5: replica delle corse', 'Position',[40 40 1100 700]);
for c = 1:2
    D = rep{c,4};  w = rep{c,5};  sel = D.t_s >= w(1) & D.t_s <= w(2) & D.ball_found == 1 & D.failsafe == 0;
    subplot(2, 2, 2*c - 1);  plot(D.t_s(sel) - w(1), D.x_raw_mm(sel) - tg(1), 'b.', D.t_s(sel) - w(1), D.y_raw_mm(sel) - tg(2), 'r.', 'MarkerSize',4);
    grid on;  ylim([-110 110]);  xlim([0 rep{c,3}]);  ylabel('errore [mm]');  title(sprintf('%s: vera', cfg(rep{c,1}).nome));  legend('x','y');
    subplot(2, 2, 2*c);  j = find(Lg(:) == 190 & KHr(:) == 0 & sx(:) == 1);  r = R{c};
    plot(r.t, squeeze(r.x(1, j, :)) - tg(1), 'b-', r.t, squeeze(r.x(2, j, :)) - tg(2), 'r-');  grid on;  ylim([-110 110]);  xlim([0 rep{c,3}]);
    title(sprintf('%s: modello, L = %d ms', cfg(rep{c,1}).nome, Lg(j)));
end
xlabel('t [s]');
figure('Name','Passo 5: configurazione A, scenari di robustezza', 'Position',[80 80 900 500]);
P = modello(nom, cfg(3), 'L',[110 150 190 190], 'b',nom.b + [0 0 0.4 -0.4], 'terr',te(:, [2 2 3 1]), 'side',[1 -1 1 -1; -1 1 -1 1], ...
    'x0',tg + [40; -30], 'tFine',80);
r = simula_banco(P);
for ax = 1:2
    subplot(2, 1, ax);  plot(r.t, squeeze(r.x(ax, :, :))' - tg(ax));  grid on;  yline([-8 8], 'k--');  ylim([-50 50]);
    ylabel(sprintf('errore %s [mm]', 'x' + (ax - 1)));
end
legend('L 110','L 150','L 190, gioco +0,4','L 190, gioco -0,4');  xlabel('t [s]');
for f = findobj('Type','figure')', exportgraphics(f, fullfile(qui, sprintf('figura_%d.png', f.Number))); end

%% ------------------------------ FUNZIONI ------------------------------
function P = modello(nom, k, varargin)
% parametri per simula_banco: impianto nominale + configurazione k + eccezioni (nome, valore)
P = struct('kp',k.kp, 'ki',k.ki, 'kd',k.kd, 'il',k.il, 'bc',k.bc, 'h',k.h, 'izone',k.izone, 'idead',k.idead, ...
    'b',nom.b, 'ds',nom.ds, 'w',nom.w, 'L',nom.L, 'terr',nom.terr, 'sig',nom.sig, 'pdrop',nom.pdrop, 'thrr',nom.thrr, 'kH',nom.kH, ...
    'x0',[144; 128.5], 'v0',[0; 0], 'side',[1; -1], 'tFine',60, 'seed',1);
for q = 1:2:numel(varargin), P.(varargin{q}) = varargin{q+1}; end
end

function k = setf(k, campo, valore), k.(campo) = valore; end

function m = criteri(r, tg)
% ultimi 20 s: errore massimo e picco-picco (asse peggiore), frame a +-6; tempo da cui resta entro +-8 mm
e = abs(r.x - tg);  sel = r.t > r.t(end) - 20;
m.emax = max(max(e(:, :, sel), [], 3), [], 1);                       % 1xN
xs = r.x(:, :, sel);  m.pp = max(max(xs, [], 3) - min(xs, [], 3), [], 1);
m.ok = m.emax <= 8 & m.pp <= 5 & r.nSat == 0;
fuori = squeeze(any(e > 8, 1));  N = size(fuori, 1);  m.t8 = nan(1, N);
for j = 1:N
    u = find(fuori(j, :), 1, 'last');
    if isempty(u), m.t8(j) = 0; elseif u < numel(r.t), m.t8(j) = r.t(u + 1); end
end
end

function p = periodo(t, x)
% periodo dal primo massimo dell'autocorrelazione dopo 0,8 s (NaN se non oscilla)
x = x(:) - mean(x);  p = NaN;  if max(x) - min(x) < 3, return; end
dt = mean(diff(t));  n = numel(x);  ac = zeros(n, 1);
for q = 1:n, ac(q) = sum(x(1:n-q+1).*x(q:n)); end
ac = ac/ac(1);  k0 = round(0.8/dt);  [pk, q] = max(ac(k0:min(n, round(8/dt))));
if pk >= 0.2, p = (q + k0 - 2)*dt; end
end

function v = prctile_(x, p)
x = sort(x(~isnan(x)));  if isempty(x), v = NaN; return; end
v = x(max(1, ceil(p/100*numel(x))));
end

function s = testo(v, f, alt)
if nargin < 3, alt = '--'; end
if isempty(v) || isnan(v), s = alt; else, s = sprintf(f, v); end
end
