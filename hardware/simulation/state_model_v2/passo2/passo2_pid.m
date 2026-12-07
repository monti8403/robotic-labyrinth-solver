% v2 07/12: pallina piena 20 mm, J = 2/5 m r^2 (prima cava 2/3)
%% PASSO2_PID  PID sulla pallina SENZA ritardo: anello chiuso, ruolo di P, I e D, assegnamento dei poli
% Teoria e scelte: Modello_stato.md, Passo 2. F5: rigenera, apre e simula modello_passo2.slx;
% dopo si puo' ripremere Run in Simulink (restano nel workspace i guadagni del PID progettato).
%
% Variabili (un asse). Da questo passo l'angolo e' in GRADI: i guadagni sono quelli di src/control.py.
%   x      posizione della pallina [mm]              v    velocita' della pallina [mm/s]
%   r      posizione desiderata (waypoint) [mm]      e    errore = r - x [mm]
%   theta  inclinazione comandata [gradi]
%   eps0   inclinazione del piano quando il comando e' zero (piano non perfettamente in bolla) [gradi]
%   kp [gradi/mm]    ki [gradi/(mm*s)]    kd [gradi/(mm/s)]
% Legge di src/control.py (la D agisce sulla velocita' misurata, non sull'errore):
%   theta = kp*e + ki*integrale(e) - kd*v

clear; close all; clc;
qui = fileparts(mfilename('fullpath'));  if isempty(qui), qui = pwd; end

%% 1. Impianto dal passo 1, in gradi
g  = 9810;  cJ = 2/5;               % pallina piena 20 mm poliestere (v2, 07/12): J = 2/5 m r^2 (prima cava 2/3)
Kg = g/(1 + cJ)*pi/180;             % [mm/s^2 per grado]
fprintf('Impianto: x'''' = Kg*(theta + eps0),  Kg = %.1f mm/s^2 per grado\n\n', Kg);

%% 2. Anello chiuso in spazio di stato (stato aumentato con l'integrale dell'errore, DiCTAr L07)
% z = [x; v; xi] con xi = integrale di e.  Ingressi [r; eps0], uscita x.
%   x'  = v
%   v'  = Kg*(kp*(r - x) + ki*xi - kd*v + eps0)
%   xi' = r - x
anello  = @(kp,ki,kd) ss([0 1 0; -Kg*kp -Kg*kd Kg*ki; -1 0 0], [0 0; Kg*kp Kg; 1 0], [1 0 0], 0, ...
    'StateName',{'x','v','xi'}, 'InputName',{'r','eps0'}, 'OutputName','x');
polChar = @(kp,ki,kd) [1, Kg*kd, Kg*kp, Kg*ki];      % s^3 + Kg*kd*s^2 + Kg*kp*s + Kg*ki
poli    = @(kp,ki,kd) roots(polChar(kp,ki,kd));
for prova = [0.18 0.01 0.12; 0.05 0.02 0.03]'      % verifica: autovalori di A = radici del polinomio
    assert(norm(sort(eig(anello(prova(1),prova(2),prova(3)).A)) - sort(poli(prova(1),prova(2),prova(3)))) < 1e-9);
end

%% 3. I guadagni provati finora, SENZA ritardo
% Con ki = 0 resta s^2 + Kg*kd*s + Kg*kp:  wn = sqrt(Kg*kp),  zeta = Kg*kd/(2*wn).
% Con il piano fuori bolla di eps0 il PD si ferma a  e = -eps0/kp  (disturbo sull'ingresso d1, DiCTAr L04).
epsEs = 0.5;                                    % [gradi] valore d'ESEMPIO: il residuo vero non e' misurato
provati = {'02/12 corsa vera', 0.18, 0.01, 0.12;  'e0r2 meno peggio', 0.08, 0, 0.07;  'e0r2 camera 50 ms', 0.08, 0, 0.10};
fprintf('3. Guadagni provati, senza ritardo:\n');
for n = 1:size(provati,1)
    [nome, kp, ki, kd] = provati{n,:};
    wn = sqrt(Kg*kp);  zeta = Kg*kd/(2*wn);
    fprintf('   %-18s kp %.2f ki %.2f kd %.2f | PD: wn %.2f rad/s, zeta %.2f | poli %s | offset %.1f gradi -> errore %.1f mm\n', ...
        nome, kp, ki, kd, wn, zeta, mat2str(poli(kp,ki,kd).', 3), epsEs, epsEs/kp);
end
fprintf('   -> senza ritardo sono tutti stabili e smorzati: l''instabilita'' del 02/12 viene dal ritardo (passo 3).\n\n');

%% 4. Assegnamento dei poli (DiCTAr L05-L06): poli desiderati -> kp, ki, kd
% Poli desiderati: coppia (zeta, wn) + polo reale -p dell'integrale.
%   (s^2 + 2*zeta*wn*s + wn^2)(s + p) = s^3 + (2*zeta*wn + p)s^2 + (wn^2 + 2*zeta*wn*p)s + wn^2*p
% Uguagliando i coefficienti a s^3 + Kg*kd*s^2 + Kg*kp*s + Kg*ki:
pidDaPoli = @(zeta, wn, p) deal((wn^2 + 2*zeta*wn*p)/Kg, wn^2*p/Kg, (2*zeta*wn + p)/Kg);   % -> [kp, ki, kd]
zeta = 0.7;          % sovraelongazione del prototipo circa 5% (L06)
wn   = 3;            % [rad/s] ESEMPIO, simile al PD del 02/12; il limite vero lo da' il ritardo (passo 3)
p    = zeta*wn/4;    % integrale 4 volte piu' lento della coppia: toglie l'offset senza disturbare il transitorio
[kp, ki, kd] = pidDaPoli(zeta, wn, p);
voluti = sort([roots([1 2*zeta*wn wn^2]); -p]);
assert(norm(sort(poli(kp,ki,kd)) - voluti) < 1e-9, 'assegnamento dei poli errato');
fprintf('4. PID per assegnamento dei poli (zeta %.1f, wn %.1f rad/s, p %.2f rad/s):\n', zeta, wn, p);
fprintf('   kp = %.3f gradi/mm, ki = %.3f gradi/(mm s), kd = %.3f gradi/(mm/s)\n', kp, ki, kd);
fprintf('   prototipo: sovraelongazione %.1f%%, assestamento 2%% circa %.1f s; offset tolto in circa 4/p = %.1f s\n\n', ...
    100*exp(-pi*zeta/sqrt(1-zeta^2)), 4/(zeta*wn), 4/p);

%% 5. Simulink: solo P, PD con piano fuori bolla, PID con piano fuori bolla
% Gradino del riferimento di 20 mm a t = 0,5 s, pallina ferma in x = 0.
xRef = 20;
casi = {'Solo P (kp 0.08)',                        0.08, 0,  0,    0;
        sprintf('PD 0.08/0.07, piano fuori bolla %.1f gradi', epsEs), 0.08, 0,  0.07, epsEs;
        sprintf('PID dai poli, piano fuori bolla %.1f gradi', epsEs), kp,   ki, kd,   epsEs};
mdl = 'modello_passo2';
if bdIsLoaded(mdl), close_system(mdl, 0); end    % toglie dalla memoria versioni vecchie del modello
creaModello(mdl, fullfile(qui, [mdl '.slx']));
ris = cell(1,3);
fprintf('5. Simulink (ode4, passo 1 ms, 15 s):\n');
for n = 1:3
    [nome, kpn, kin, kdn, epsn] = casi{n,:};
    in = Simulink.SimulationInput(mdl);
    in = setVariable(in, 'Kg',Kg);   in = setVariable(in, 'xRef',xRef);  in = setVariable(in, 'eps0',epsn);
    in = setVariable(in, 'kp',kpn);  in = setVariable(in, 'ki',kin);     in = setVariable(in, 'kd',kdn);
    out = sim(in);
    t = out.dati.time;  s = out.dati.signals.values;           % [x theta r eps0]
    xl = lsim(anello(kpn,kin,kdn), s(:,3:4), t, 'zoh');      % stesso anello chiuso, dalle matrici
    % Scarto di circa 0,01 mm dovuto al gradino che cade dentro un passo di ode4: scala col passo
    % (provato: 1e-3 s -> 9,6e-3 mm, 1e-4 s -> 9,6e-4 mm), non e' un errore del modello.
    assert(max(abs(xl - s(:,1))) < 1e-3*xRef, 'Simulink diverso dal modello di stato');
    dopo = t >= 0.5;
    ris{n} = struct('nome',nome, 't',t, 's',s);
    fprintf('   %-42s picco %5.1f mm | errore finale %5.2f mm | inclinazione max %.2f gradi\n', ...
        nome, max(s(dopo,1)), s(end,1) - xRef, max(abs(s(:,2))));
end
assert(max(ris{1}.s(:,1)) > 1.95*xRef, 'solo P dovrebbe oscillare senza smorzarsi');
assert(abs(ris{2}.s(end,1) - xRef - epsEs/0.08) < 0.05, 'errore del PD diverso da eps0/kp');
assert(abs(ris{3}.s(end,1) - xRef) < 0.05, 'il PID dovrebbe annullare l''errore');
fprintf('   verifiche: Simulink = modello di stato; PD si ferma a eps0/kp; PID a errore zero\n');

% Variabili per ripremere Run in Simulink: PID progettato, piano fuori bolla di 0,5 gradi
eps0 = epsEs;

%% 6. Figura
figure('Name','Passo 2: P, PD, PID senza ritardo', 'Position',[100 80 900 760]);
for n = 1:3
    subplot(3,1,n);  t = ris{n}.t;  s = ris{n}.s;
    plot(t, s(:,1), 'b', t, s(:,3), 'k--', 'LineWidth',1.3);  grid on;  ylabel('x [mm]');
    title(ris{n}.nome);  ylim([-10 45]);
    if n == 1, legend('pallina x','riferimento r','Location','southeast'); end
end
xlabel('t [s]');

%% ------------------------------ FUNZIONI ------------------------------
function creaModello(mdl, fileMdl)
% Pallina Kg/s^2 in anello chiuso con il PID di src/control.py; eps0 = piano fuori bolla.
if isfile(fileMdl), delete(fileMdl); end    % si rigenera: niente avviso di nome duplicato
new_system(mdl);
set_param(mdl, 'Solver','ode4', 'FixedStep','1e-3', 'StopTime','15');
b = @(tipo, nome, varargin) add_block(tipo, [mdl '/' nome], varargin{:});
l = @(da, a) add_line(mdl, da, a, 'autorouting','on');
b('simulink/Sources/Step', 'r', 'Time','0.5', 'Before','0', 'After','xRef');
b('simulink/Math Operations/Sum', 'errore', 'Inputs','+-');
b('simulink/Math Operations/Gain', 'kp', 'Gain','kp');
b('simulink/Continuous/Integrator', 'integrale', 'InitialCondition','0');
b('simulink/Math Operations/Gain', 'ki', 'Gain','ki');
b('simulink/Math Operations/Gain', 'kd', 'Gain','kd');
b('simulink/Math Operations/Sum', 'theta', 'Inputs','++-');
b('simulink/Sources/Constant', 'piano fuori bolla', 'Value','eps0');
b('simulink/Math Operations/Sum', 'theta reale', 'Inputs','++');
b('simulink/Math Operations/Gain', 'Kg', 'Gain','Kg');
b('simulink/Continuous/Integrator', 'v', 'InitialCondition','0');
b('simulink/Continuous/Integrator', 'x', 'InitialCondition','0');
b('simulink/Signal Routing/Mux', 'Mux', 'Inputs','4');
b('simulink/Sinks/To Workspace', 'dati', 'VariableName','dati', 'SaveFormat','Structure With Time');
b('simulink/Signal Routing/Mux', 'x e r', 'Inputs','2');
b('simulink/Sinks/Scope', 'Scope', 'NumInputPorts','2');
l('r/1', 'errore/1');           l('x/1', 'errore/2');
l('errore/1', 'kp/1');          l('errore/1', 'integrale/1');   l('integrale/1', 'ki/1');   l('v/1', 'kd/1');
l('kp/1', 'theta/1');           l('ki/1', 'theta/2');           l('kd/1', 'theta/3');
l('theta/1', 'theta reale/1');  l('piano fuori bolla/1', 'theta reale/2');
l('theta reale/1', 'Kg/1');     l('Kg/1', 'v/1');               l('v/1', 'x/1');
l('x/1', 'Mux/1');  l('theta/1', 'Mux/2');  l('r/1', 'Mux/3');  l('piano fuori bolla/1', 'Mux/4');  l('Mux/1', 'dati/1');
l('x/1', 'x e r/1');  l('r/1', 'x e r/2');  l('x e r/1', 'Scope/1');  l('theta/1', 'Scope/2');
Simulink.BlockDiagram.arrangeSystem(mdl);
save_system(mdl, fileMdl);
if usejava('desktop'), open_system(mdl); end
end
