%% SIMULAZIONE_LABIRINTO_E0R2  Percorso nel labirinto: comandi ai servo senza PID e con PID
%
% Come si usa: F5 (circa un minuto). Figure in figure_e0r2/. Risultati: README.md accanto.
% Dati del banco (branch exp/2026-12-02-paper-maze-e2e, commit 664f9e3):
%   docs/bench_data/closedloop_enrico_20261202_190233.csv  prima corsa vera (o copia in dati/)
%   docs/bench_data/screenshot_waypoints.json   percorso A* (copiato nella sezione 5)
%   docs/bench_data/stiction_summary.json       soglie di distacco (sezione 3)
% Convenzioni come e0r1: alfa = roll, beta = pitch; servo X dal pitch, servo Y dal roll.
% Pallina in mm sull'immagine rettificata (x a destra, y in basso), come src/vision.py.
% Segni come la config: invert_x = invert_y = true, swap_xy = false -> roll = uy, pitch = -ux.
% Le ipotesi sono marcate IPOTESI nella sezione 3.

close all; clc;
qui = fileparts(mfilename('fullpath'));
if isempty(qui), qui = pwd; end
dirFig = fullfile(qui, 'figure_e0r2');  if ~isfolder(dirFig), mkdir(dirFig); end
col = struct('X',hex('#2a78d6'),'Y',hex('#eb6834'),'testo2',hex('#52514e'),'nullo',hex('#d9d8d3'), ...
             'superficie',hex('#fcfcfb'),'neutro',hex('#8a8983'));

%% 1. Oggetto reale: geometria (Contract B v1.0, Design_e1r0), servo (firmware e0r2), trim (M2)
geo.zAsseY     = -18;    % Z_ASSE_INF
geo.zAsseX     =  18;    % Z_ASSE_INF + DIST_ASSI
geo.rBraccetto = 20;     % BRACCETTO
geo.Lbacchetta = 57;     % ASTA
geo.rServo     = 80;     % R_ALBERO
geo.rAttacco   = 100;    % R_ATTACCO
geo.zAttacco   = 36;     % zAsseX + Z_ATTACCO: perno sotto il piano
p = completa(geo);       % zServo = -21 = Z_ALBERO

p.usCentro   = [1456 1558];   % NEUTRO_US
p.usPerGrado = [11.1 11.1];   % US_PER_GRADO, STIMATO
p.segno      = [-1 -1];       % VERSO
p.usMin      = [1000 1000];
p.usMax      = [2000 2000];
p.tiltMax    = 6;             % tilt_max_deg
p.trim       = [2.0 -0.9];    % roll_trim_deg, pitch_trim_deg: bolla vera dal test di distacco

%% 2. Verifiche della cinematica: se una fallisce lo script si ferma qui
verifiche(p, qui);
F = tabellaDiretta(p, -55:55);     % cinematica diretta tabulata (servo -> piano)

%% 3. Pallina, attriti, gioco e ritardi
dist = [4.4 -0.4; 0.2 -2.0];       % distacco misurato [gradi]: roll +/-, pitch +/- (stiction_summary.json)
mezzaBanda = (dist(:,1) - dist(:,2))'/2;          % 2.4 roll, 1.1 pitch
m.k      = 3/5;       % pallina cava di plastica da 14 mm
m.gioco  = [2 2];     % gioco del piano [gradi picco-picco], roll e pitch: misurato col telefono
m.thR    = mezzaBanda(2) - m.gioco(2)/2;   % resistenza al rotolamento: quel che resta del distacco pitch (0.1)
m.c      = 0;         % IPOTESI niente attrito viscoso (pallina leggera, velocita' basse)
m.g      = 9810;      % [mm/s^2]
m.fps    = 1/0.048;   % periodo dei frame mediano della corsa vera
m.latCam = 0.150;     % CALIBRATO sulla corsa vera (sezione 4): esposizione -> frame al PC
latIpotesi = 0.050;   % quanto avevo ipotizzato in e0r1
m.latPc  = 0.0045;    % misurato: elaborazione pura sul PC (test_log, sessione 2)
m.latSer = 0.0023;    % meta' del round trip ACK misurato su e0r2
m.Tpwm   = 0.020;     % il servo legge il nuovo impulso al periodo PWM successivo
m.vmax   = 282;       % IPOTESI servo a vuoto [gradi/s]
m.sigma  = 0.1;       % misurato: 0.06-0.08 mm a pallina ferma nel log
m.dt     = 0.001;
m.box    = [0 208; 0 197];   % piano visto dalla camera [mm]
m.scala  = [1 1];     % gradi veri del servo per grado comandato (US_PER_GRADO e' stimato)
m.rotCam = 0;         % rotazione degli assi dell'immagine rispetto a quelli del piano [gradi]
% Gioco che spiegherebbe da solo il distacco su entrambi gli assi
giocoDist = 2*(mezzaBanda - m.thR);       % 4.6 roll, 2.0 pitch
fprintf(['Distacco misurato: meta'' banda roll %.1f, pitch %.1f gradi. Con gioco %g gradi resta %.1f di rotolamento;\n' ...
    '   il roll avrebbe bisogno di %.1f gradi di gioco per tornare.\n'], mezzaBanda, m.gioco(2), m.thR, giocoDist(1));

pidBase = struct('tipo','pid','kp',0.18,'ki',0.01,'kd',0.12,'lim',p.tiltMax,'intLim',25,'fc',4.5);

%% 4. Validazione sulla corsa vera (guadagni di base, dall'istante di armamento)
% Il ritardo di tutta la catena, camera compresa, si legge nel log: e' il tempo tra il comando
% che cambia segno (inviato) e la pallina che inverte l'accelerazione (vista nei frame).
fileLog = fullfile(qui,'..','..','docs','bench_data','closedloop_enrico_20261202_190233.csv');   % nella repo
if ~isfile(fileLog), fileLog = fullfile(qui,'dati','closedloop_enrico_20261202_190233.csv'); end
L = readtable(fileLog);
i0  = find(L.uart_ack_rtt_ms >= 0, 1);                 % primo comando inviato (PID azzerato da 'r')
fin = i0 + find(L.ball_found(i0:end) == 0, 1) - 2;     % ultimo frame con la pallina
ii  = i0:fin;
tI  = L.t_s(ii)' - L.t_s(i0) + L.t_total_pc_ms(ii)'/1000;   % comando inviato
tC  = L.t_s(ii)' - L.t_s(i0) + L.t_capture_ms(ii)'/1000;    % frame consegnato al PC
vera.x = [L.x_raw_mm(ii) L.y_raw_mm(ii)]';
cmdV   = [L.roll_cmd_deg(ii) L.pitch_cmd_deg(ii)]';
segnoAcc = [-1 1];                                          % x segue -pitch, y segue +roll
dVera  = ritardo(tI, cmdV([2 1],:) - p.trim([2 1])', tC, vera.x, segnoAcc);
wpLog  = unique([L.wp_x_mm(ii) L.wp_y_mm(ii)], 'rows', 'stable')';
% PWM spento prima dell'armamento: piano fermo gia' inclinato, pallina trattenuta dal distacco
scVal  = struct('x0',vera.x(:,1), 'wp',wpLog, 'idx0',1, 'acc',8, 'T',tC(end), 'ferma',false, 'q0',cmdV(:,1));
casiVal = {sprintf('ipotesi e0r1 (camera %.0f ms)', 1000*latIpotesi), latIpotesi; ...
           sprintf('calibrato (camera %.0f ms)', 1000*m.latCam), m.latCam};
rV = cell(2,1);
fprintf('Validazione sulla corsa vera (%.1f s): comando -> inversione della pallina %.0f ms\n', tC(end), 1000*dVera);
for c = 1:2
    mv = m;  mv.latCam = casiVal{c,2};
    r = simula(pidBase, scVal, mv, p, F);  rV{c} = r;
    Xk = r.x(:, min(round(r.t/m.dt) + 1, size(r.x,2)));
    dSim = ritardo(r.t + mv.latCam + mv.latPc, r.cmd([2 1],:) - p.trim([2 1])', r.t + mv.latCam, Xk, segnoAcc);
    xs = interp1(r.tx', r.x', tC - mv.latCam)';
    errAx = sqrt(mean((xs - vera.x).^2, 2, 'omitnan'));
    fprintf('   %-26s comando -> inversione %3.0f ms, scarto RMS x %4.1f mm, y %4.1f mm%s\n', casiVal{c,1}, ...
        1000*dSim, errAx, ternario(r.fuori, sprintf(', esce a %.1f s', r.tx(end)), ''));
end

%% 5. Percorso dello screenshot: senza PID, PID di base, PID proposto
start = [119.4; 93.1];
W = [107.12 90.48; 105.04 88.4; 96.72 80.08; 96.72 55.12; 88.4 46.8; 59.28 42.64; ...
     48.88 30.16; 40.56 21.84; 26.0 21.84; 23.92 21.84]';
P = [start W(:,2:end)];          % WaypointManager parte dal secondo waypoint
margine = (25 - 14)/2;           % corridoio 25 mm, pallina 14 mm
scP = struct('x0',start, 'wp',W, 'idx0',2, 'acc',8, 'T',30, 'ferma',true, 'P',P);

% Senza PID: inclinazioni calcolate in anticipo dal percorso e inviate alla cieca
thFF = 2;                        % inclinazione di picco del profilo [gradi]
ff = feedforward(P, m, thFF);
scF = scP;  scF.T = ff.t(end) + 3;
rA = simula(struct('tipo','ff','ff',ff), scF, m, p, F);
rB = simula(pidBase, scP, m, p, F);

% Peggior caso plausibile: camera a 200 ms, servo a meta' velocita', gioco dal distacco
peggio = m;  peggio.latCam = 0.200;  peggio.vmax = m.vmax/2;  peggio.gioco = giocoDist;
% Che cosa cambierebbe togliendo il ritardo della camera (frame in coda nel buffer)
veloce = m;  veloce.latCam = latIpotesi;

% Mappa kp-kd (ki = 0) sul percorso: tempo al goal e scostamento massimo, nei tre modelli
kpV = 0.01:0.01:0.12;  kdV = 0:0.01:0.10;
modelli = {m, peggio, veloce};
tG = nan(numel(kdV), numel(kpV), 3);  dv = tG;
for i = 1:numel(kdV)
    for j = 1:numel(kpV)
        g = pidBase;  g.kp = kpV(j);  g.kd = kdV(i);  g.ki = 0;
        for c = 1:3
            r = simula(g, scP, modelli{c}, p, F);  tG(i,j,c) = r.tGoal;  dv(i,j,c) = r.maxDev;
        end
    end
end
dentro    = dv(:,:,1) <= margine & ~isnan(tG(:,:,2));     % nominale entro il margine, arriva anche nel peggiore
dentroVel = dv(:,:,3) <= margine;
[pidNew, criterio] = scegli(pidBase, kpV, kdV, tG(:,:,1), dv(:,:,1), dentro, margine);
pidVel = scegli(pidBase, kpV, kdV, tG(:,:,3), dv(:,:,3), dentroVel, margine);
rN  = simula(pidNew, scP, m, p, F);
rNp = simula(pidNew, scP, peggio, p, F);
rNv = simula(pidVel, scP, veloce, p, F);

fprintf('Percorso di %.0f mm fino al goal, margine laterale %.1f mm:\n', sum(vecnorm(diff(P,1,2))), margine);
riga = @(nome, r) fprintf('   %-34s %s, scostamento massimo %s, us servo X %4.0f..%4.0f, servo Y %4.0f..%4.0f\n', ...
    nome, arrivo(r), mm(r.maxDev), min(r.us(1,:)), max(r.us(1,:)), min(r.us(2,:)), max(r.us(2,:)));
riga(sprintf('senza PID (profilo a %g gradi)', thFF), rA);
riga(sprintf('PID di base %.2f/%.2f/%.2f', pidBase.kp, pidBase.ki, pidBase.kd), rB);
riga(sprintf('PID proposto %.2f/0/%.2f', pidNew.kp, pidNew.kd), rN);
riga('   proposto, peggior caso', rNp);
fprintf('   proposta = %s\n', criterio);
riga(sprintf('camera a %.0f ms: PID %.2f/0/%.2f', 1000*latIpotesi, pidVel.kp, pidVel.kd), rNv);

%% 6. Figure
% f1: validazione
fg = nuovaFig('Validazione', 1320, 450);
tl = tiledlayout(fg,1,3,'TileSpacing','compact','Padding','compact');
colV = {col.neutro, col.Y};
for a = 1:2
    ax = nexttile(tl); stileAssi(ax, col); hold(ax,'on');
    for c = 1:numel(rV)
        plot(ax, rV{c}.tx + casiVal{c,2}, rV{c}.x(a,:), 'Color',colV{c}, 'LineWidth',1.8, 'DisplayName',casiVal{c,1});
    end
    plot(ax, tC, vera.x(a,:), 'k.', 'MarkerSize',9, 'DisplayName','corsa vera');
    xlabel(ax,'tempo dall''armamento [s]'); ylabel(ax, sprintf('%s pallina [mm]', 'x'+(a-1)));
    title(ax, sprintf('%s nel tempo', 'x'+(a-1)), 'FontSize',12);
    if a == 1, legend(ax,'Box','off','Location','northwest'); end
end
ax = nexttile(tl); stileAssi(ax, col); hold(ax,'on');
for c = 1:numel(rV), plot(ax, rV{c}.x(1,:), rV{c}.x(2,:), 'Color',colV{c}, 'LineWidth',1.5); end
plot(ax, vera.x(1,:), vera.x(2,:), 'k.-', 'MarkerSize',9);
plot(ax, wpLog(1,:), wpLog(2,:), 'ks', 'MarkerFaceColor','w');
set(ax,'YDir','reverse'); axis(ax,'equal'); xlim(ax, m.box(1,:)); ylim(ax, m.box(2,:));
xlabel(ax,'x [mm]'); ylabel(ax,'y [mm]'); title(ax,'Traiettoria (quadrati = waypoint)','FontSize',12);
salva(fg, dirFig, 'f1_validazione');

% f2: traiettorie sul percorso
casi = {rA, rB, rN, rNv};  colC = {col.X, col.neutro, col.Y, col.testo2};
nomi = {'senza PID', 'PID di base', 'PID proposto', sprintf('PID con camera a %.0f ms', 1000*latIpotesi)};
fg = nuovaFig('Percorso', 760, 700); ax = axes(fg); stileAssi(ax, col); hold(ax,'on');
plot(ax, P(1,:), P(2,:), '-', 'Color',[col.nullo 0.6], 'LineWidth',22, 'HandleVisibility','off');
plot(ax, P(1,:), P(2,:), 'k:', 'DisplayName','percorso A*');
for c = 1:4, plot(ax, casi{c}.x(1,:), casi{c}.x(2,:), 'Color',colC{c}, 'LineWidth',1.8, 'LineStyle',ternario(c==4,'--','-'), 'DisplayName',nomi{c}); end
plot(ax, P(1,:), P(2,:), 'ks', 'MarkerFaceColor','w', 'HandleVisibility','off');
set(ax,'YDir','reverse'); axis(ax,'equal'); xlim(ax, m.box(1,:)); ylim(ax, m.box(2,:));
xlabel(ax,'x [mm]'); ylabel(ax,'y [mm]'); legend(ax,'Box','off','Location','southeast');
title(ax, {'Percorso dello screenshot', '\rmfascia grigia indicativa del corridoio; quadrati = waypoint'}, 'FontSize',12);
salva(fg, dirFig, 'f2_percorso');

% f3: comandi ai servo
fg = nuovaFig('Comandi ai servo', 1320, 470);
tl = tiledlayout(fg,1,2,'TileSpacing','compact','Padding','compact');
nomeServo = {'servo X (pitch)','servo Y (roll)'};
for s = 1:2
    ax = nexttile(tl); stileAssi(ax, col); hold(ax,'on');
    for c = 1:3, stairs(ax, casi{c}.t, casi{c}.us(s,:), 'Color',colC{c}, 'LineWidth',1.3, 'DisplayName',nomi{c}); end
    usTrim = round(inUs(rad2deg(inversa(deg2rad(p.trim(:)), p)), p));
    yline(ax, usTrim(s), ':', 'bolla (trim)', 'Color',col.testo2, 'HandleVisibility','off');
    xlabel(ax,'tempo [s]'); ylabel(ax,'comando [\mus]'); title(ax, nomeServo{s}, 'FontSize',12);
    if s == 1, legend(ax,'Box','off'); end
end
salva(fg, dirFig, 'f3_comandi_servo');

% f4: scostamento laterale e mappa dei guadagni
fg = nuovaFig('Scostamento', 1320, 500);
tl = tiledlayout(fg,1,2,'TileSpacing','compact','Padding','compact');
ax = nexttile(tl); stileAssi(ax, col); hold(ax,'on');
for c = 1:4, plot(ax, casi{c}.tDev, casi{c}.dev, 'Color',colC{c}, 'LineWidth',1.6, 'LineStyle',ternario(c==4,'--','-'), 'DisplayName',nomi{c}); end
ylim(ax, [0 40]);
yline(ax, margine, '--', sprintf('margine %.1f mm', margine), 'Color',col.testo2, 'HandleVisibility','off');
xlabel(ax,'tempo [s]'); ylabel(ax,'distanza dal percorso [mm]'); legend(ax,'Box','off');
title(ax,'Scostamento laterale fino al goal','FontSize',12);
ax = nexttile(tl);
imagesc(ax, kpV, kdV, min(dv(:,:,1), 20), 'AlphaData', ~isnan(tG(:,:,1)));
set(ax,'YDir','normal','Color',col.nullo,'FontSize',10,'TickDir','out');
colormap(ax, rampa({'#123a6b','#2a78d6','#e9f2fc'})); cb = colorbar(ax); cb.Label.String = 'scostamento massimo [mm]';
hold(ax,'on');
if any(dentro(:)), contour(ax, kpV, kdV, double(dentro), [0.5 0.5], 'Color',col.Y, 'LineWidth',2); end
if any(dentroVel(:)), contour(ax, kpV, kdV, double(dentroVel), [0.5 0.5], '--', 'Color',col.testo2, 'LineWidth',2); end
plot(ax, pidNew.kp, pidNew.kd, 'p', 'MarkerSize',14, 'MarkerFaceColor',col.Y, 'MarkerEdgeColor','k');
plot(ax, pidVel.kp, pidVel.kd, 'd', 'MarkerSize',9, 'MarkerFaceColor','w', 'MarkerEdgeColor','k');
xlabel(ax,'k_p [°/mm]'); ylabel(ax,'k_d [°/(mm/s)]');
title(ax, {'Percorso con k_i = 0, camera calibrata (base 0.18/0.12 fuori scala)', ...
    sprintf('\\rmgrigio = non arriva; arancio = entro %.1f mm; tratteggio e rombo = camera a %.0f ms', ...
    margine, 1000*latIpotesi)}, 'FontSize',11);
salva(fg, dirFig, 'f4_scostamento');
fprintf('SIMULAZIONE_OK\n');

%% ------------------------------ FUNZIONI ------------------------------

function r = simula(ctl, sc, m, p, F)
% Camera -> LPF + PID (src/control.py) -> segni, trim e taglio -> firmware (IK, us interi) -> PWM
% -> servo a velocita' limitata -> cinematica -> gioco -> pallina che rotola con resistenza.
% ctl.tipo = 'ff': niente camera, si inviano le inclinazioni precalcolate ctl.ff.
rng(1);
Tf = 1/m.fps;  N = round(sc.T/m.dt);  nF = ceil(sc.T/Tf) + 1;
trim = p.trim(:);  lim = p.tiltMax;  h = m.gioco(:)/2;
rr = m.k*m.g*sind(m.thR);
Rc = [cosd(m.rotCam) -sind(m.rotCam); sind(m.rotCam) cosd(m.rotCam)];   % assi immagine ruotati sugli assi del piano
x = sc.x0;  v = [0;0];
q0 = trim;  if isfield(sc, 'q0'), q0 = sc.q0(:); end
th = rad2deg(inversa(deg2rad(q0), p));  us = round(inUs(th, p));
th = th.*m.scala(:);  thTgt = th;                             % servo fermi alla posa iniziale (bolla)
qp = [bilineare(F,F.alfa,th); bilineare(F,F.beta,th)];        % piano con il gioco centrato
thL = rad2deg(inversa(deg2rad(trim), p)).*m.scala(:);         % il trim e' la bolla vera, misurata
qL = [bilineare(F,F.alfa,thL); bilineare(F,F.beta,thL)];
coda = zeros(3,0);  lp = sc.x0;  I = [0;0];  idx = sc.idx0;  nWp = size(sc.wp,2);
r.tGoal = NaN;  r.fuori = false;  tFrame = 0;  k = 0;
r.t = nan(1,nF);  r.us = nan(2,nF);  r.cmd = r.us;  r.x = nan(2,N);
for n = 1:N
    t = (n-1)*m.dt;
    if t >= tFrame - 1e-12                   % nuovo frame
        if strcmp(ctl.tipo, 'pid')
            z = x + m.sigma*randn(2,1);
            w = 2*pi*ctl.fc*Tf;  al = w/(1+w);  f = al*z + (1-al)*lp;  vf = (f - lp)/Tf;  lp = f;
            goal = false;                     % WaypointManager.update
            while idx <= nWp && norm(sc.wp(:,idx) - f) <= sc.acc
                if idx == nWp, goal = true; break; end
                idx = idx + 1;
            end
            e = sc.wp(:,idx) - f;  u = zeros(2,1);
            for a = 1:2                       % SingleAxisPID.update
                prop = min(max(I(a) + e(a)*Tf, -ctl.intLim), ctl.intLim);
                uu = ctl.kp*e(a) + ctl.ki*prop - ctl.kd*vf(a);
                if abs(uu) <= ctl.lim || (uu > ctl.lim && e(a) < 0) || (uu < -ctl.lim && e(a) > 0), I(a) = prop; end
                u(a) = min(max(ctl.kp*e(a) + ctl.ki*I(a) - ctl.kd*vf(a), -ctl.lim), ctl.lim);
            end
        else
            goal = norm(sc.wp(:,end) - x) <= sc.acc;
            u = interp1(ctl.ff.t', ctl.ff.u', t, 'linear', 0)';
        end
        if goal && isnan(r.tGoal), r.tGoal = t; end
        if goal && sc.ferma, break; end       % main.py: al goal torna al trim (HOLD)
        cmd = min(max([u(2); -u(1)] + trim, -lim), lim);      % axes_to_tilt + trim + taglio
        [thC, ok] = inversa(deg2rad(cmd), p);
        if all(ok)
            us = min(max(round(inUs(rad2deg(thC), p)), p.usMin'), p.usMax');
            tA = t + m.latCam + m.latPc + m.latSer;
            coda(:,end+1) = [ceil(tA/m.Tpwm)*m.Tpwm; daUs(us, p)]; %#ok<AGROW>
        end
        k = k + 1;  r.t(k) = t;  r.us(:,k) = us;  r.cmd(:,k) = cmd;
        tFrame = tFrame + Tf;
    end
    while ~isempty(coda) && coda(1,1) <= t + 1e-12
        thTgt = coda(2:3,1).*m.scala(:);  coda(:,1) = [];
    end
    th = th + min(max(thTgt - th, -m.vmax*m.dt), m.vmax*m.dt);
    qs = [bilineare(F,F.alfa,th); bilineare(F,F.beta,th)];
    qp = min(max(qp, qs - h), qs + h);       % gioco: il piano segue il servo solo a fine corsa
    ei = qp - qL;                            % inclinazione rispetto alla bolla vera
    drive = Rc*(m.k*m.g*[-sind(ei(2)); cosd(ei(2))*sind(ei(1))]);
    sp = norm(v);
    if sp > 0,                    acc = drive - rr*v/sp - m.c*v;
    elseif norm(drive) > rr,      acc = drive*(1 - rr/norm(drive));
    else,                         acc = [0;0];
    end
    vN = v + acc*m.dt;
    if sp > 0 && dot(vN, v) <= 0, vN = [0;0]; end    % la resistenza ferma la pallina, non la respinge
    v = vN;  x = x + v*m.dt;  r.x(:,n) = x;
    if any(x < m.box(:,1) | x > m.box(:,2)), r.fuori = true; break; end
end
r.t = r.t(1:k);  r.us = r.us(:,1:k);  r.cmd = r.cmd(:,1:k);
r.x = r.x(:, 1:find(~isnan(r.x(1,:)), 1, 'last'));  r.tx = (0:size(r.x,2)-1)*m.dt;
if isfield(sc, 'P')
    sel = 1:10:size(r.x,2);
    r.dev = distPolilinea(r.x(:,sel), sc.P);  r.tDev = r.tx(sel);
    r.maxDev = max(r.dev);
    if r.fuori || isnan(r.tGoal), r.maxDev = Inf; end
end
end

function ff = feedforward(P, m, thPicco)
% Senza PID: su ogni tratto moto da fermo a fermo con accelerazione sinusoidale (cicloide),
% inclinazioni dalla dinamica inversa del modello nominale (senza gioco ne' resistenza).
aMax = m.k*m.g*sind(thPicco);  dt = 0.01;
T = [];  U = [];  t0 = 0;
for s = 1:size(P,2)-1
    d = P(:,s+1) - P(:,s);  Ls = norm(d);
    n = ceil(sqrt(2*pi*Ls/aMax)/dt);  Ts = n*dt;  tau = (0:n-1)*dt;
    A = d/Ls * (2*pi*Ls/Ts^2*sin(2*pi*tau/Ts));
    ux = asind(A(1,:)/(m.k*m.g));
    uy = asind(A(2,:)./(m.k*m.g*cosd(ux)));
    T = [T, t0 + tau];  U = [U, [ux; uy]];  t0 = t0 + Ts; %#ok<AGROW>
end
ff.t = [T t0];  ff.u = [U [0;0]];
end

function d = ritardo(tI, eff, tC, X, segno)
% Ritardo medio tra il comando che cambia segno (inviato a tI) e l'estremo della velocita'
% della pallina nei frame (consegnati a tC). eff = [pitch; roll] rispetto alla bolla.
vel = diff(X,1,2)./diff(tC);  tV = (tC(1:end-1) + tC(2:end))/2;
d = [];
for a = 1:2
    e = segno(a)*eff(a,:);
    for z = find(e(1:end-1).*e(2:end) < 0 & abs(e(1:end-1) - e(2:end)) > 1)
        tz = tI(z) + (tI(z+1) - tI(z))*e(z)/(e(z) - e(z+1));
        w = find(tV > tz & tV < tz + 0.4);
        if numel(w) < 3, continue; end
        [~, j] = max(sign(e(z))*vel(a,w));
        if j > 1 && j < numel(w), d(end+1) = tV(w(j)) - tz; end %#ok<AGROW>
    end
end
d = mean(d);
end

function [g, criterio] = scegli(g, kpV, kdV, tG, dv, dentro, margine)
% Il piu' rapido fra quelli dentro il margine; se non ce n'e', quello che si scosta meno.
if any(dentro(:))
    c = tG;  c(~dentro) = NaN;
    criterio = sprintf('il piu'' rapido che resta entro %.1f mm e arriva anche nel peggior caso', margine);
else
    c = dv;  c(isinf(c)) = NaN;
    criterio = sprintf('NESSUNO resta entro %.1f mm: quello che si scosta meno', margine);
end
[~, k] = min(c(:));  [i, j] = ind2sub(size(c), k);
g.kp = kpV(j);  g.kd = kdV(i);  g.ki = 0;
end

function d = distPolilinea(X, P)
d = inf(1, size(X,2));
for s = 1:size(P,2)-1
    a = P(:,s);  ab = P(:,s+1) - a;
    tt = min(max(((X - a)'*ab)'/(ab'*ab), 0), 1);
    d = min(d, vecnorm(X - (a + ab.*tt)));
end
end

function s = arrivo(r)
if r.fuori, s = 'ESCE dal piano';
elseif isnan(r.tGoal), s = 'NON arriva al goal';
else, s = sprintf('arriva al goal in %.1f s', r.tGoal);
end
end

function s = mm(d), if isinf(d), s = '   --  '; else, s = sprintf('%4.1f mm', d); end, end
function s = ternario(c, a, b), if c, s = a; else, s = b; end, end

function p = completa(geo)
% Al neutro braccetto orizzontale verso l'esterno e bacchetta che chiude il triangolo.
p = geo;
scarto = p.rAttacco - p.rServo - p.rBraccetto;
assert(abs(scarto) < p.Lbacchetta, 'Bacchetta troppo corta per chiudere al neutro');
p.zServo = p.zAttacco - sqrt(p.Lbacchetta^2 - scarto^2);
p.u = [1 0; 0 1; 0 0];      % direzione del braccetto al neutro
p.S = [p.rServo*p.u(1:2,:); p.zServo p.zServo];
p.b = [p.rAttacco*p.u(1:2,:); p.zAttacco p.zAttacco];
end

function R = rotX(a), c = cos(a); s = sin(a); R = [1 0 0; 0 c -s; 0 s c]; end
function R = rotY(b), c = cos(b); s = sin(b); R = [c 0 s; 0 1 0; -s 0 c]; end

function [Pm, R, Cx, Cy, Ry] = muovi(P, q, p)
% Punti solidali al piano. P = punti al neutro (3xN), q = [alfa; beta] [rad]. R = Ry(beta)*Rx(alfa).
Ry = rotY(q(2));
R  = Ry*rotX(q(1));
Cy = [0; 0; p.zAsseY];
Cx = Cy + Ry*[0; 0; p.zAsseX - p.zAsseY];
Pm = Cx + R*(P - [0; 0; p.zAsseX]);
end

function [th, ok] = inversa(q, p)
% Dal piano ai servo, forma chiusa (identica al firmware): a*cos(theta) + b*sin(theta) = c.
B = muovi(p.b, q, p);
r = p.rBraccetto;
th = nan(2,1); ok = false(2,1);
for i = 1:2
    d = B(:,i) - p.S(:,i);
    a = 2*r*dot(d, p.u(:,i));
    b = 2*r*d(3);
    c = dot(d,d) + r^2 - p.Lbacchetta^2;
    if abs(c) <= hypot(a,b)
        th(i) = atan2(b,a) - acos(c/hypot(a,b));   % ramo che contiene il neutro
        ok(i) = true;
    end
end
end

function [g, Gq, Gth] = vincoli(q, th, p)
% g = errore di chiusura delle bacchette, Gq = dg/dq, Gth = dg/dtheta.
[B, ~, Cx, Cy, Ry] = muovi(p.b, q, p);
ez = [0;0;1];
A = p.S + p.rBraccetto*(p.u.*cos(th') + ez.*sin(th'));
t = -p.u.*sin(th') + ez.*cos(th');
w = B - A;
g = sum(w.^2,1)' - p.Lbacchetta^2;
dBa = cross(repmat(Ry*[1;0;0],1,2), B - Cx);
dBb = cross(repmat([0;1;0],1,2),    B - Cy);
Gq  = 2*[sum(w.*dBa,1)', sum(w.*dBb,1)'];
Gth = -2*p.rBraccetto*sum(w.*t,1)';
end

function [q, conv] = diretta(th, p, q0)
% Dai servo al piano: Newton con Jacobiana analitica.
q = q0; conv = false;
for it = 1:40
    [g, Gq] = vincoli(q, th, p);
    if norm(g,inf) < 1e-9, conv = true; return; end
    if rcond(Gq) < 1e-12, return; end
    q = q - Gq\g;
end
end

function us = inUs(thGradi, p)
us = p.usCentro' + p.segno'.*p.usPerGrado'.*thGradi;
end

function th = daUs(us, p)
th = (us - p.usCentro')./(p.segno'.*p.usPerGrado');
end

function F = tabellaDiretta(p, asseTh)
% Piano [gradi] in funzione degli angoli servo [gradi] su griglia a passo 1, per interpolare.
n = numel(asseTh);  A = nan(n);  B = nan(n);  cen = nan(2,n);
i0 = find(asseTh == 0);
for i = [i0:n, i0-1:-1:1]
    if i == i0, qs = [0;0]; elseif i > i0, qs = cen(:,i-1); else, qs = cen(:,i+1); end
    for js = {i0:n, i0:-1:1}
        q0 = qs;
        for j = js{1}
            th = deg2rad([asseTh(i); asseTh(j)]);
            [q, conv] = diretta(th, p, q0);
            [thq, okq] = inversa(q, p);
            if ~conv || ~all(okq) || norm(thq - th, inf) > 1e-7, break; end
            A(i,j) = rad2deg(q(1));  B(i,j) = rad2deg(q(2));  q0 = q;
            if j == i0, cen(:,i) = q; end
        end
    end
end
F.asse = asseTh;  F.alfa = A;  F.beta = B;   % riga = theta servo X, colonna = theta servo Y
lim = sort(daUs([p.usMin; p.usMax]', p), 2);
sel = @(i) asseTh >= floor(lim(i,1)) & asseTh <= ceil(lim(i,2));
assert(~any(isnan(A(sel(1), sel(2))), 'all'), 'Tabella cinematica: buchi dentro la finestra 1000-2000 us');
end

function v = bilineare(F, M, th)
x = th(1) - F.asse(1) + 1;  y = th(2) - F.asse(1) + 1;
i = min(max(floor(x),1), numel(F.asse)-1);  j = min(max(floor(y),1), numel(F.asse)-1);
fx = x - i;  fy = y - j;
v = (1-fx)*(1-fy)*M(i,j) + fx*(1-fy)*M(i+1,j) + (1-fx)*fy*M(i,j+1) + fx*fy*M(i+1,j+1);
end

function verifiche(p, qui)
% 1) neutro
[th, ok] = inversa([0;0], p);
assert(all(ok) && norm(th) < 1e-9, 'Neutro: theta deve essere zero');
% 2) Jacobiana analitica contro differenze finite
rng(0); h = 1e-6;
for k = 1:100
    q = deg2rad(16*rand(2,1) - 8);
    [th, ok] = inversa(q, p); assert(all(ok));
    [~, Gq, Gth] = vincoli(q, th, p);
    Dn = zeros(2);
    for j = 1:2
        e = zeros(2,1); e(j) = h;
        Dn(:,j) = (inversa(q+e,p) - inversa(q-e,p))/(2*h);
    end
    assert(norm(Dn - (-diag(Gth)\Gq), inf) < 1e-5, 'Jacobiana analitica errata');
end
% 3) IK identica al firmware (tabella di tools/run_unit_tests.py): roll, pitch, theta X, theta Y
fw = [ 0  0    0.0000   0.0000
       6  0   -0.1935  31.1851
       0  6  -30.6623  -0.0448
       6  6  -30.8720  31.3394
      -6 -6   30.6340 -31.4897];
errFw = 0;
for k = 1:size(fw,1)
    [t0, ok] = inversa(deg2rad(fw(k,1:2)'), p); assert(all(ok));
    errFw = max(errFw, max(abs(rad2deg(t0) - fw(k,3:4)')));
end
assert(errFw < 1e-3, 'Disaccordo con la IK del firmware: %.4f gradi', errFw);
% 4) diretta(inversa(q)) = q e us -> theta -> us
for q = deg2rad([3 -2; -6 6; 5 5]')
    [th, ~] = inversa(q, p);  [qr, conv] = diretta(th, p, [0;0]);
    assert(conv && norm(qr - q, inf) < 1e-10, 'Diretta non torna sull''inversa');
end
us = [1300 1650; 1700 1400];
assert(norm(inUs(daUs(us, p), p) - us, inf) < 1e-9, 'daUs non e'' l''inversa di inUs');
% 5) distanza dalla polilinea su un caso noto
assert(norm(distPolilinea([5 13; 3 -4], [0 10; 0 0]) - [3 5]) < 1e-12, 'distPolilinea errata');
fprintf('Verifiche: cinematica (scarto dal firmware %.1e gradi) e geometria del percorso: OK\n', errFw);
end

%% ---- grafica ----
function c = hex(s), c = sscanf(s(2:end),'%2x%2x%2x')'/255; end

function cm = rampa(colori)
x = linspace(0,1,numel(colori));
cm = interp1(x, cell2mat(cellfun(@hex,colori','UniformOutput',false)), linspace(0,1,256));
end

function f = nuovaFig(nome, w, h)
f = figure('Name',nome,'NumberTitle','off','Color',[252 252 251]/255,'Position',[60 60 w h]);
try, theme(f,'light'); catch, end
end

function salva(f, dirFig, nome)
exportgraphics(f, fullfile(dirFig,[nome '.png']), 'Resolution',150, 'BackgroundColor',[252 252 251]/255);
end

function stileAssi(ax, col)
set(ax,'Color',col.superficie,'XColor',col.testo2,'YColor',col.testo2,'FontSize',10, ...
    'Box','off','TickDir','out','GridColor',col.nullo,'GridAlpha',1);
grid(ax,'on');
end
