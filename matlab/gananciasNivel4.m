% GANANCIASNIVEL4  Nivel 4: gain scheduling. ¿Cuánto cambia K con la velocidad?
% Calcula la tabla K(v) y Gff(v) que usa el LQR final (controlLateralLQR) y
% la dibuja. Marca la banda de velocidades que se ve en E3.
% Usa: parametrosLQR, tablaGananciasLQR (-> modeloErrores, calcularLQR).

if ~exist('p','var') || ~isfield(p,'Cad'), parametrosLQR; end
tb = tablaGananciasLQR(p);

% Comparación con el modelo Euler de los niveles 0-3 (K fija a v_set)
[Ad,Bd,Q,R] = modeloEuler(p);  K_fija = calcularLQR(Ad,Bd,Q,R);
K7 = interp1(tb.v, tb.K, p.v_set);
fprintf('K fija niveles 0-3 (Euler, %g m/s) = [%7.4f %7.4f %7.4f %7.4f]\n', p.v_set, K_fija);
fprintf('K tabla nivel 4    (ZOH,   %g m/s) = [%7.4f %7.4f %7.4f %7.4f]\n', p.v_set, K7);
for v = [4 7 10 14]
    fprintf('v = %4.1f m/s -> K = [%7.4f %7.4f %7.4f %7.4f]   Gff = %7.4f\n', ...
            v, interp1(tb.v,tb.K,v), interp1(tb.v,tb.Gff,v));
end
% Variación de K en la banda real de E3 (6,5-10 m/s aprox.)
b = tb.v >= 6.5 & tb.v <= 10;
var_pct = 100*(max(tb.K(b,:)) - min(tb.K(b,:))) ./ abs(K7);
fprintf('Variación de K entre 6,5 y 10 m/s: [%4.1f %4.1f %4.1f %4.1f] %%\n', var_pct);

figure('Name','Nivel 4 - gain scheduling','Color','w','Position',[100 100 1000 420]);
subplot(1,2,1); hold on; grid on
yl = [0, 1.1*max(tb.K(:))];
fill([6.5 10 10 6.5],[yl(1) yl(1) yl(2) yl(2)],[0.9 0.9 0.9], ...
    'EdgeColor','none','HandleVisibility','off');      % banda de velocidades de E3
cK = [0 0.45 0.74; 0.85 0.33 0.10; 0.93 0.69 0.13; 0.49 0.18 0.56];
for i = 1:4, plot(tb.v, tb.K(:,i), 'Color', cK(i,:), 'LineWidth', 1.4); end
ylim(yl);
xlabel('v_x [m/s]'); ylabel('k_i');
title('K(v): ganancias LQR para cada velocidad');
legend('k_1 (e_y)','k_2 (de_y)','k_3 (e_\psi)','k_4 (de_\psi)','Location','east');
text(6.7, 0.95*yl(2), 'banda E3', 'FontSize', 9);
subplot(1,2,2);
plot(tb.v, tb.Gff, 'k', 'LineWidth', 1.4); grid on; hold on
L = p.ld + p.lt;  plot(tb.v, L*ones(size(tb.v)), 'k--');
xlabel('v_x [m/s]'); ylabel('G_{ff} [rad·m]');
title('Prealimentación: \delta_{ff} = G_{ff}(v)·\kappa');
legend('G_{ff}(v)','Ackermann L','Location','best');
