% VALIDARMODELOERRORES  ¿Se parece el modelo en errores (modeloErrores) a la planta (pasoDinamico)?
% Se ejecuta desde matlab/. Lazo abierto: recta, vx = 8 m/s y volante senoidal.
% Comparo e_y (= Y, porque la pista es el eje X) y r del modelo lineal con los de la planta.
% Dos amplitudes: 0,02 rad (neumático lineal) y 0,45 rad (el neumático satura).
% Guarda la figura en ../docs/figuras/validacion_modelo.png y escribe la tabla en pantalla.

clear; close all
parametrosLQR;                          % mismos parámetros del vehículo que el .mlx
v  = 8;  dt = p.dt;  T = 3;             % velocidad, paso y duración [s]
t  = 0:dt:T;  n = numel(t);
amps = [0.02 0.45];                     % amplitud del volante [rad]
w_d  = 2*pi/2;                          % volante senoidal de periodo 2 s

[Ad, Bd] = modeloErrores(v, p, dt);     % modelo discreto (ZOH) a 8 m/s, w = 0 en recta

f = figure('Name', 'Validación del modelo en errores', 'Color', 'w', 'Position', [100 100 900 600]);
fprintf('\n| Amplitud de delta | a_y máx | Error en r |\n|---|---|---|\n');
for ia = 1:numel(amps)
    delta = amps(ia)*sin(w_d*t);

    % ---- Planta: pasoDinamico. Fx compensa las resistencias para mantener vx ~ 8 m/s
    z  = [0; 0; 0; v; 0; 0];
    Zp = zeros(6, n);  Zp(:,1) = z;
    for k = 1:n-1
        Ra = 0.5*p.rho*p.Cd*p.Af*z(4)^2;  Rr = p.fr*p.m*p.g;
        Fx = Ra + Rr + 2000*(v - z(4));
        z  = pasoDinamico(z, [Fx; delta(k)], p, dt);
        Zp(:,k+1) = z;
    end
    ay_pl = [diff(Zp(5,:))/dt, NaN] + Zp(4,:).*Zp(6,:);    % a_y = dvy/dt + vx*r

    % ---- Modelo lineal: x = [e_y; de_y; e_psi; de_psi], de_psi = r en recta
    x  = zeros(4, 1);
    Xm = zeros(4, n);
    for k = 1:n-1
        x = Ad*x + Bd*delta(k);
        Xm(:,k+1) = x;
    end

    % ---- Métricas
    err_r  = 100*max(abs(Xm(4,:) - Zp(6,:))) / max(abs(Zp(6,:)));
    ay_max = max(abs(ay_pl), [], 'omitnan') / p.g;
    fprintf('| %.2f rad | %.2f g | %.1f %% |\n', amps(ia), ay_max, err_r);

    % ---- Figura: izquierda e_y, derecha r
    subplot(2, 2, 2*ia-1); hold on; grid on
    plot(t, Zp(2,:), 'b', 'LineWidth', 1.2);  plot(t, Xm(1,:), 'r--', 'LineWidth', 1.2);
    ylabel('e_y = Y [m]');  title(sprintf('|\\delta| = %.2f rad', amps(ia)));
    legend('pasoDinamico', 'modelo lineal', 'Location', 'northwest');
    subplot(2, 2, 2*ia); hold on; grid on
    plot(t, Zp(6,:), 'b', 'LineWidth', 1.2);  plot(t, Xm(4,:), 'r--', 'LineWidth', 1.2);
    ylabel('r [rad/s]');  title(sprintf('Error en r: %.1f %%', err_r));
end
subplot(2,2,3); xlabel('t [s]');  subplot(2,2,4); xlabel('t [s]');

if exist('../docs/figuras', 'dir')
    exportgraphics(f, '../docs/figuras/validacion_modelo.png', 'Resolution', 150);
    fprintf('Figura guardada en ../docs/figuras/validacion_modelo.png\n');
end
