% PRUEBANIVEL1_PREVIEW  Comprueba previewCurvatura: las kappa_i del horizonte
% deben caer EXACTAMENTE sobre la curva kappa(s) de la pista, también al
% cruzar la línea de meta (pista cerrada).

parametrosMPC;
centro = generarPista(3.0);
pista  = prepararPista(centro, 5);
Ts = 0.05;  N = 20;  v = 10;
[~, ~, pista] = previewCurvatura(pista, pista.P(1,1), pista.P(1,2), 0, Ts, 1);  % añade s y L
s = pista.s;  L = pista.L;

% Dos posiciones de prueba: antes de la curva más cerrada y antes de meta
[~, iMax] = max(abs(pista.kappa));
casos = {'Antes de la curva más cerrada', mod(iMax - 10 - 1, numel(s)) + 1;
         'Cruzando la meta',              numel(s) - 3};

figure('Name','Nivel 1: preview de curvatura','Color','w');
plot(s, pista.kappa, 'k-', 'LineWidth', 1); hold on; grid on;
for c = 1:size(casos,1)
    i0 = casos{c,2};
    X = pista.P(i0,1);  Y = pista.P(i0,2);
    [kap, s0] = previewCurvatura(pista, X, Y, v, Ts, N);
    s_i = mod(s0 + (0:N)'*v*Ts, L);
    plot(s_i, kap, 'o', 'LineWidth', 1.2);
    % Error frente a la curva "verdadera" (interpolación directa)
    kref = interp1([s; L], [pista.kappa; pista.kappa(1)], s_i);
    fprintf('%-32s  s0 = %6.2f m  ve %4.1f m  max|err| = %.1e 1/m  kappa max = %.3f 1/m (R = %.1f m)\n', ...
        casos{c,1}, s0, N*v*Ts, max(abs(kap - kref)), max(abs(kap)), 1/max(abs(kap)));
end
xlabel('s [m]'); ylabel('\kappa [1/m]');
legend('\kappa(s) de la pista', casos{:,1}, 'Location', 'best');
title(sprintf('Horizonte N T_s = %.1f s a %g m/s', N*Ts, v));