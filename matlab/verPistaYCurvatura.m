% VERPISTAYCURVATURA  Ayuda para leer la figura del nivel 1: la pista vista
% desde arriba (X, Y) junto a su curvatura kappa(s), con las mismas marcas de
% distancia s en las dos, y los puntos del horizonte del MPC en ambas.

centro = generarPista(3.0);
pista  = prepararPista(centro, 5);
Ts = 0.05;  N = 20;  v = 10;
[~, ~, pista] = previewCurvatura(pista, pista.P(1,1), pista.P(1,2), 0, Ts, 1);
s = pista.s;  L = pista.L;  P = pista.P;
[~, iMax] = max(abs(pista.kappa));
i0 = mod(iMax - 10 - 1, numel(s)) + 1;                 % mismo punto que la prueba
[kap, s0] = previewCurvatura(pista, P(i0,1), P(i0,2), v, Ts, N);
s_i = mod(s0 + (0:N)'*v*Ts, L);
Xi = interp1([s; L], [P(:,1); P(1,1)], s_i);  Yi = interp1([s; L], [P(:,2); P(1,2)], s_i);

figure('Name','Pista y curvatura','Color','w','Position',[100 100 1100 450]);
subplot(1,2,1); hold on; axis equal; grid on;
scatter(P(:,1), P(:,2), 12, pista.kappa, 'filled'); colormap(jet); cb = colorbar; ylabel(cb, '\kappa [1/m]');
plot(Xi, Yi, 'ko', 'MarkerSize', 6, 'LineWidth', 1.2);
plot(P(1,1), P(1,2), 'ks', 'MarkerSize', 10, 'MarkerFaceColor', 'g');
for sm = 0:50:200
    [~, j] = min(abs(s - sm));
    text(P(j,1)+2, P(j,2)+2, sprintf('s=%d', sm), 'FontWeight', 'bold');
end
quiver(P(1,1), P(1,2), P(3,1)-P(1,1), P(3,2)-P(1,2), 4, 'w', 'LineWidth', 1.5);
xlabel('X [m]'); ylabel('Y [m]'); title('Pista desde arriba (color = \kappa)');

subplot(1,2,2); hold on; grid on;
plot(s, pista.kappa, 'w-', 'LineWidth', 1);
plot(s_i, kap, 'ko', 'MarkerSize', 6, 'LineWidth', 1.2);
yl = [0 0.2];
for sm = 0:50:200, plot([sm sm], yl, ':', 'Color', [0.5 0.5 0.5]); end
xlabel('s: metros recorridos desde la salida [m]'); ylabel('\kappa = 1/R [1/m]');
title('La misma pista "estirada": curvatura frente a distancia');
text(5, 0.17, {'\kappa alto  = curva cerrada (R pequeño)', '\kappa \approx 0 = casi recta'});

