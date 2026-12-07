function [a, tA] = rigioca_comandi(tW, cmd, tA, Q)
% RIGIOCA_COMANDI  Comandi registrati (scritti al tempo tW) -> servo -> gioco -> pallina, ad anello aperto.
% Restituisce l'accelerazione della pallina negli istanti dei frame tA (arrivo al PC), per N varianti
% (colonne): Q.La = scrittura -> servo [s], Q.Lcam = esposizione -> arrivo [s], Q.w [gradi/s], Q.b, Q.ds [gradi],
% Q.sg (+1 roll, -1 pitch). Solo un asse. Serve a confrontare ritardo e guadagno del modello con i log.
Kg = 9810*5/7*pi/180;  tauS = 0.010;  dsOff = 0.018;  dt = 1e-3;
N = numel(Q.La);  t = (tW(1):dt:tA(end))';  nT = numel(t);
s = cmd(1)*ones(1, N);  phi = s;  mov = false(1, N);
acc = zeros(nT, N);
for n = 1:nT
    tgt = cmd(max(1, sum(tW <= t(n) - Q.La, 1)))';      % ultimo comando arrivato al servo (per variante)
    err = tgt - s;
    mov = mov | abs(err) > Q.ds;
    s = s + mov.*min(max(err*(dt/tauS), -Q.w*dt), Q.w*dt);
    mov = mov & abs(tgt - s) > dsOff;
    phi = min(max(phi, s - Q.b/2), s + Q.b/2);
    acc(n, :) = Q.sg*Kg*phi;                            % il livello si stima dopo (costante)
end
a = interp1(t, acc, tA(:) - Q.Lcam(1), 'previous');
if numel(unique(Q.Lcam)) > 1
    for k = 1:N, a(:, k) = interp1(t, acc(:, k), tA(:) - Q.Lcam(k), 'previous'); end
end
end
