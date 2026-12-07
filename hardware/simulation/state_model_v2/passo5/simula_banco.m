function r = simula_banco(P)
% SIMULA_BANCO  Simulazione discreta del banco (07/12), N prove insieme (una per colonna).
% Fisica a passo 1 ms, controllo a ogni frame come in src/ (main.py, vision.py, control.py).
% Riga 1 = asse x dell'immagine (comandato dal pitch), riga 2 = asse y (comandato dal roll).
%
% Catena per asse:  frame (posizione vera + rumore, pallina persa a caso)
%   -> step_ball_filter (EMA 4,5 Hz, velocita' = differenza del filtrato, reset alla ripresa)
%   -> SingleAxisPID (integrale in mm*s limitato, integrazione condizionata, taglio +-6)
%   -> axes_to_tilt (invert_x = invert_y = true: roll = uy, pitch = -ux) + trim
%   -> BacklashCompensator (picco/valle con isteresi, sul comando ASSOLUTO) -> taglio +-6
%   -> ritardo puro L (camera + PC + seriale + PWM, tutto sul comando)
%   -> servo (parte se l'errore supera ds: stick-slip, poi corre a w gradi/s) -> gioco b -> pallina
% Pallina: x'' = sg*Kg*(piano - livello) con attrito di rotolamento thrr (gradi), Kg = 5/7 g (piena).
%
% Campi di P (1xN o 2xN; scalari e colonne 2x1 si espandono):
%   kp ki kd il h            guadagni, integral_limit [mm*s], backlash_hysteresis_deg
%   bc (2x)                  backlash_pitch_deg; backlash_roll_deg (compensazione nel software)
%   izone idead              integra solo con idead <= |e| < izone [mm] (Inf e 0 = codice attuale)
%   b ds (2x)                gioco del piano e banda di partenza del servo [gradi]
%   w L                      velocita' del servo [gradi/s], ritardo puro [ms, intero]
%   terr (2x)                livello vero - trim [gradi]
%   sig pdrop thrr           rumore [mm], probabilita' di frame senza pallina, rotolamento [gradi]
%   x0 v0 (2x)               partenza [mm, mm/s] in coordinate del foglio
%   side (2x)                lato del gioco alla partenza (+1/-1): servo = livello + side*b/2
%   kH (2x, opzionale)       spostamento apparente della pallina con l'inclinazione [mm/grado] (omografia fissa)
%   tFine seed               durata [s], seme del generatore (ripetibile)
% Uscita: r.t (1xK) istanti dei frame, r.x (2xNxK) posizione vera, r.cmd (2xNxK) comando inviato,
%         r.f (2xNxK) posizione filtrata, r.found (NxK), r.nSat (1xN) frame a +-6 gradi negli ultimi 20 s
%         (con P.leggero = true solo r.t, r.x, r.nSat)

g = 9810;  Kg = g*5/7*pi/180;             % [mm/s^2 per grado] pallina piena 20 mm
trim = [-0.9; 2.0];  sg = [-1; 1];        % pitch_trim, roll_trim; pitch>0 manda la pallina verso -x
tgt = [104.0; 98.5];  lim = 6;  fc = 4.5;  tauS = 0.010;  dsOff = 0.018;
bordo = [10 198; 10 187];                 % centro pallina (raggio 10) dentro il foglio 208 x 197

N = 1;  for f = fieldnames(P)', N = max(N, size(P.(f{1}), 2)); end
e1 = @(v) repmat(v, 1, N/size(v,2));      % espande 1x1 -> 1xN
e2 = @(v) repmat(v, 2/size(v,1), N/size(v,2));
kp = e1(P.kp); ki = e1(P.ki); kd = e1(P.kd); il = e1(P.il); h = e2(P.h); bc = e2(P.bc);
izone = e1(P.izone);  idead = zeros(1, N);  if isfield(P, 'idead'), idead = e1(P.idead); end
b = e2(P.b); ds = e2(P.ds); w = e1(P.w); L = e1(round(P.L));
lev = trim + e2(P.terr); sig = e1(P.sig); pdrop = e1(P.pdrop); fr = Kg*e2(P.thrr);
x = e2(P.x0); v = e2(P.v0); side = e2(P.side);
kH = zeros(2, N);  if isfield(P, 'kH'), kH = e2(P.kH); end

rng(P.seed);
% istanti dei frame: 48 ms (94%) o 64 ms (6%, frame saltato) come nei CSV del 07/12 (media 49 ms)
nF = ceil(P.tFine/0.048) + 2;  dtF = 0.048 + 0.016*(rand(1, nF) < 0.06);
tF = cumsum(dtF);  tF = tF(tF <= P.tFine);  K = numel(tF);  kF = round(tF*1000);

% stato
phi = lev;  s = phi + side.*b/2;  tgtS = s;  mov = false(2, N);          % piano a livello, servo a un lato del gioco
I = zeros(2, N);  dir = zeros(2, N);  anc = zeros(2, N);  ancOk = false(2, N);
fpos = x;  fOk = false(1, N);  prevF = false(1, N);  lastSeen = zeros(1, N);
lastCmd = repmat(trim, 1, N);
Lmax = 512;  cv = zeros(2, N, Lmax);  cn = false(1, N, Lmax);
leggero = isfield(P, 'leggero') && P.leggero;     % ricerca: salva solo la posizione vera e la saturazione
r.t = tF;  r.x = zeros(2, N, K, 'single');  r.nSat = zeros(1, N);  kSat = find(tF > P.tFine - 20, 1);
if ~leggero, r.cmd = r.x;  r.f = r.x;  r.found = false(N, K); end
kk = 1;  tPrev = 0;  dt = 1e-3;  col = 1:N;

for n = 1:kF(end)
    % ---- frame: camera, filtro, PID, compensatore ----
    if kk <= K && n == kF(kk)
        tNow = n*dt;  dtS = tNow - tPrev;  tPrev = tNow;
        found = rand(1, N) >= pdrop;
        meas = x + kH.*(phi - lev) + sig.*randn(2, N);
        lastSeen(found) = tNow;
        % step_ball_filter
        rst = found & (~prevF | dtS > 0.25 | ~fOk);
        upd = found & ~rst;
        w0 = 2*pi*fc*dtS;  al = w0/(1 + w0);
        fNew = al*meas + (1 - al)*fpos;
        vel = zeros(2, N);
        vel(:, upd) = (fNew(:, upd) - fpos(:, upd))/dtS;
        fpos(:, upd) = fNew(:, upd);  fpos(:, rst) = meas(:, rst);  fOk = fOk | found;
        prevF = found;
        % failsafe (pallina persa > 500 ms): reset di PID, compensatore e filtro, comando neutro
        fs = (tNow - lastSeen) > 0.5;
        I(:, fs) = 0;  dir(:, fs) = 0;  ancOk(:, fs) = false;  fOk(fs) = false;  prevF(fs) = false;
        ctl = found & ~fs;
        cmd = lastCmd;  cmd(:, fs) = repmat(trim, 1, nnz(fs));
        % SingleAxisPID.update
        e = tgt - fpos;
        pT = kp.*e;  dT = -kd.*vel;
        pint = min(max(I + e.*dtS.*(abs(e) < izone & abs(e) >= idead), -il), il);
        uu = pT + ki.*pint + dT;
        ok = (abs(uu) <= lim) | (uu > lim & e < 0) | (uu < -lim & e > 0);
        ok = ok & ctl;
        I(ok) = pint(ok);
        u = min(max(pT + ki.*I + dT, -lim), lim);
        c = sg.*u + trim;                          % axes_to_tilt + trim
        % BacklashCompensator.apply (stato all'ingresso, come nel codice)
        act = (bc > 1e-9) & ctl;
        new = act & ~ancOk;  anc(new) = c(new);  ancOk(new) = true;
        go = act & ~new;  hh = h - 1e-12;
        z = go & dir == 0;  dl = c - anc;
        zu = z & dl >= hh;  zd = z & dl <= -hh;
        pz = go & dir > 0;  pa = pz & c > anc;  pf = pz & ~pa & c <= anc - hh;
        nz = go & dir < 0;  na = nz & c < anc;  nf = nz & ~na & c >= anc + hh;
        dir(zu | nf) = 1;  dir(zd | pf) = -1;
        sw = zu | zd | pa | pf | na | nf;  anc(sw) = c(sw);
        cOut = c + 0.5*bc.*dir.*act;
        cOut = min(max(cOut, -lim), lim);
        cmd(:, ctl) = cOut(:, ctl);
        lastCmd = cmd;
        % al servo dopo il ritardo L
        q = mod(n + L - 1, Lmax) + 1;
        li = 2*(col - 1) + 2*N*(q - 1);
        cv(li + 1) = cmd(1, :);  cv(li + 2) = cmd(2, :);  cn(col + N*(q - 1)) = true;
        r.x(:, :, kk) = x;
        if kk >= kSat, r.nSat = r.nSat + any(abs(cmd) >= lim - 1e-6, 1); end
        if ~leggero, r.cmd(:, :, kk) = cmd;  r.f(:, :, kk) = fpos;  r.found(:, kk) = found'; end
        kk = kk + 1;
    end
    % ---- comando che arriva al servo in questo ms ----
    q = mod(n - 1, Lmax) + 1;
    m = cn(1, :, q);
    if any(m)
        tgtS(:, m) = cv(:, m, q);  cn(1, m, q) = false;
    end
    % ---- servo (stick-slip: parte oltre ds, si ferma entro dsOff), gioco, pallina ----
    err = tgtS - s;
    mov = mov | abs(err) > ds;
    s = s + mov.*min(max(err*(dt/tauS), -w*dt), w*dt);
    mov = mov & abs(tgtS - s) > dsOff;
    phi = min(max(phi, s - b/2), s + b/2);
    drive = sg.*Kg.*(phi - lev);
    a = (v ~= 0).*(drive - fr.*sign(v)) + (v == 0).*sign(drive).*max(abs(drive) - fr, 0);
    vn = v + a*dt;  vn(v.*vn < 0) = 0;
    x = x + vn*dt;  v = vn;
    fuori = x < bordo(:, 1) | x > bordo(:, 2);
    x = min(max(x, bordo(:, 1)), bordo(:, 2));  v(fuori) = 0;
end
end
