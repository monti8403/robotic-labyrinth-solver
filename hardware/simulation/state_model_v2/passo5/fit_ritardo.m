function [tau, G, livello, R2] = fit_ritardo(tA, x, tW, cmd, sg)
% FIT_RITARDO  Ritardo efficace e guadagno tra comando scritto e accelerazione vista nei frame.
% Accelerazione: parabola sui 7 frame intorno a ciascuno; modello a(tA) = sg*G*(cmd(tA - tau) - livello),
% cmd tenuto costante tra due scritture. Si cerca tau (0-400 ms) col miglior R^2.
% Stesso stimatore sui log veri e sulla simulazione: il gioco finisce dentro tau in tutti e due.
tA = tA(:);  x = x(:);  tW = tW(:);  cmd = cmd(:);
a = nan(size(x));
for k = 4:numel(x) - 3
    c = polyfit(tA(k-3:k+3) - tA(k), x(k-3:k+3), 2);  a(k) = 2*c(1);
end
ok = ~isnan(a);  best = [-inf 0 0 0];
for tt = 0:0.005:0.4
    j = discretize(tA(ok) - tt, [tW; inf]);
    if any(isnan(j)), j(isnan(j)) = 1; end
    M = [sg*cmd(j), -sg*ones(nnz(ok), 1)];  co = M\a(ok);
    r2 = 1 - sum((M*co - a(ok)).^2)/sum((a(ok) - mean(a(ok))).^2);
    if r2 > best(1), best = [r2 tt co(1) co(2)/co(1)]; end
end
R2 = best(1);  tau = best(2);  G = best(3);  livello = best(4);
end
