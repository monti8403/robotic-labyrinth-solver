% v2 07/12: pallina piena 20 mm, J = 2/5 m r^2 (prima cava 2/3)
%% PASSO1_PALLINA  Modello della pallina su un asse: piano inclinato -> pallina che rotola
% Teoria e scelte: Modello_stato.md, Passo 1. F5: rigenera e apre modello_passo1.slx e lo simula;
% dopo si puo' ripremere Run in Simulink (K e theta0 restano nel workspace).
%
% Variabili (un asse; vale uguale per roll e pitch):
%   x      posizione della pallina lungo l'asse [mm]
%   v      velocita' della pallina [mm/s]
%   theta  inclinazione del piano [rad]: theta > 0 = il lato +x e' piu' basso, la pallina va verso +x
% Equazione: x'' = K*sin(theta) ~ K*theta,   K = g/(1 + J/(m r^2))

clear; close all; clc;
qui = fileparts(mfilename('fullpath'));  if isempty(qui), qui = pwd; end

%% 1. Parametri
g  = 9810;            % [mm/s^2]
cJ = 2/5;             % pallina piena 20 mm poliestere (v2, 07/12): sfera piena uniforme, J = cJ*m*r^2 (prima cava 2/3, guscio sottile)
K  = g/(1 + cJ);      % [mm/s^2 per rad] = 5/7 g
Kgrado = K*pi/180;    % [mm/s^2 per grado]: i guadagni di src/control.py sono in gradi e mm
fprintf('K = %.0f mm/s^2 per rad = %.1f mm/s^2 per grado (pallina cava 14 mm di prima: %.1f)\n', K, Kgrado, g/(1+2/3)*pi/180);
fprintf('Errore di sin(theta) ~ theta a 6 gradi: %.2f%%\n', 100*(1 - sind(6)/deg2rad(6)));

%% 2. Modello di stato (notazione DiCTAr: z' = A z + B u, y = C z + D u)
A = [0 1; 0 0];   B = [0; K];   C = [1 0];   D = 0;
pallina = ss(A, B, C, D, 'StateName',{'x','v'}, 'InputName','theta', 'OutputName','x');
G = tf(pallina)                                   %#ok<NOPTS>  K/s^2: doppio integratore
fprintf('Poli: %s -> due integratori: con il piano in bolla la pallina resta dove e''\n', mat2str(pole(G)'));

%% 3. Verifica in Simulink: piano inclinato di 2 gradi, pallina ferma al centro
% Il modello si rigenera a ogni F5, cosi' resta sempre allineato allo script:
% eventuali modifiche fatte a mano in Simulink vanno riportate qui in creaModello.
theta0 = deg2rad(2);
mdl = 'modello_passo1';
if bdIsLoaded(mdl), close_system(mdl, 0); end    % toglie dalla memoria versioni vecchie del modello
creaModello(mdl, fullfile(qui, [mdl '.slx']));
if usejava('desktop'), open_system(mdl); end     % lo mostra in Simulink
out = sim(mdl);
t = out.dati.time;  x = out.dati.signals.values;
xTeoria = 0.5*K*theta0*t.^2;                      % moto uniformemente accelerato
assert(max(abs(x - xTeoria)) < 1e-6*max(xTeoria), 'Simulink diverso dalla formula');
fprintf('Simulink = 1/2 K theta t^2: OK. A 2 gradi la pallina fa 100 mm in %.2f s\n', sqrt(2*100/(K*theta0)));

figure('Name','Passo 1');
plot(t, x, 'b', t, xTeoria, 'r--', 'LineWidth',1.4);  grid on;
xlabel('t [s]');  ylabel('x [mm]');  legend('Simulink', '1/2 K \theta t^2', 'Location','northwest');
title('Piano inclinato di 2 gradi, pallina partita da ferma');

%% ------------------------------ FUNZIONI ------------------------------
function creaModello(mdl, fileMdl)
% theta -> K -> integratore (v) -> integratore (x)
if isfile(fileMdl), delete(fileMdl); end    % si rigenera: niente avviso di nome duplicato
new_system(mdl);  set_param(mdl, 'StopTime','1');
add_block('simulink/Sources/Step',          [mdl '/theta'], 'Time','0', 'Before','0', 'After','theta0');
add_block('simulink/Math Operations/Gain',  [mdl '/K'], 'Gain','K');
add_block('simulink/Continuous/Integrator', [mdl '/v'], 'InitialCondition','0');
add_block('simulink/Continuous/Integrator', [mdl '/x'], 'InitialCondition','0');
add_block('simulink/Sinks/Scope',           [mdl '/Scope']);
add_block('simulink/Sinks/To Workspace',    [mdl '/dati'], 'VariableName','dati', 'SaveFormat','Structure With Time');
add_line(mdl, 'theta/1', 'K/1');  add_line(mdl, 'K/1', 'v/1');  add_line(mdl, 'v/1', 'x/1');
add_line(mdl, 'x/1', 'Scope/1');  add_line(mdl, 'x/1', 'dati/1');
Simulink.BlockDiagram.arrangeSystem(mdl);
save_system(mdl, fileMdl);
end
