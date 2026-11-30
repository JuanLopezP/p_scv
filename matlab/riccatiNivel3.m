% RICCATINIVEL3  Nivel 3: de dónde sale K.
% Resuelve la ecuación de Riccati discreta iterando HACIA ATRÁS, guarda cómo
% evoluciona K en cada iteración y la compara con dlqr.
% Se repite con R x100 para ver el efecto del peso del volante.
% Además simula el lazo cerrado LINEAL desde e_y = 0,1 m para comparar el
% "tiempo de convergencia de K" con el tiempo real de corrección del coche.
%
% Usa: parametrosLQR.m, modeloEuler.m (los mismos que los niveles 0-2).
% Fuentes: apuntes §4.3; Franklin-Powell-Workman §9.3 (pp. 422-430).

clear; parametrosLQR;                    % p.v_set = 7 m/s, dt = 0,002 s
[Ad, Bd, Q, R0] = modeloEuler(p);

casos   = {R0, 100*R0};
nombres = {'R (Bryson)', 'R x 100'};
N   = 3000;                              % pasos hacia atrás
tol = 1e-3;                              % "estable" = a menos del 0,1 % de K final

figure('Name','Nivel 3 - convergencia de Riccati','Color','w');
for c = 1:2
    R = casos{c};
    P = Q;                               % final del horizonte: solo queda Q
    Khist = zeros(N,4);
    for k = 1:N
        K = (R + Bd'*P*Bd) \ (Bd'*P*Ad); % mejor volante dado el coste futuro P
        P = Q + Ad'*P*(Ad - Bd*K);       % coste futuro un paso más atrás
        Khist(k,:) = K;
    end
    Kfin = Khist(end,:);

    % Iteración a partir de la cual las 4 k están a menos del 0,1 % de su valor final
    relerr = max(abs(Khist - Kfin) ./ abs(Kfin), [], 2);
    it_est = find(relerr > tol, 1, 'last') + 1;

    % Comparación con dlqr (si está la Control System Toolbox)
    if exist('dlqr','file') == 2 || exist('dlqr','builtin')
        Kd = dlqr(Ad, Bd, Q, R);
        dif = max(abs(Kd - Kfin));
    else
        Kd = nan(1,4); dif = nan;
    end

    % Lazo cerrado lineal: x0 = [0,1 m; 0; 0; 0], ¿cuándo baja e_y del 5 %?
    Acl = Ad - Bd*Kfin;  x = [0.1;0;0;0];  T = 3;  M = round(T/p.dt);
    ey = zeros(M,1);
    for k = 1:M, ey(k) = x(1); x = Acl*x; end
    t_corr = p.dt * find(abs(ey) > 0.005, 1, 'last');

    fprintf('\n== %s ==\n', nombres{c});
    fprintf('K iterada = [%8.4f %8.4f %8.4f %8.4f]\n', Kfin);
    fprintf('K dlqr    = [%8.4f %8.4f %8.4f %8.4f]   (máx. diferencia %.1e)\n', Kd, dif);
    fprintf('K estable (0,1 %%) desde la iteración %d  ->  %.2f s de horizonte\n', it_est, it_est*p.dt);
    fprintf('Corrección de e_y = 0,1 m hasta el 5 %% (lazo lineal): %.2f s\n', t_corr);

    subplot(2,2,c);
    plot(1:N, Khist, 'LineWidth', 1.2); grid on; hold on
    yl = ylim;  plot([it_est it_est], yl, 'k--', 'HandleVisibility','off');
    title(sprintf('%s: K estable en %d it. (%.2f s)', nombres{c}, it_est, it_est*p.dt));
    xlabel('iteraciones hacia atrás'); ylabel('k_i');
    legend('k_1 (e_y)','k_2 (de_y)','k_3 (e_\psi)','k_4 (de_\psi)','Location','best');

    subplot(2,2,3); hold on
    plot((0:M-1)*p.dt, ey, 'LineWidth', 1.2);
    res(c).K = Kfin; res(c).it = it_est; res(c).tcorr = t_corr; res(c).ey = ey;
end
subplot(2,2,3); grid on; xlabel('t [s]'); ylabel('e_y [m]');
title('Lazo cerrado lineal desde e_y = 0,1 m'); legend(nombres);

% Volante inicial pedido por cada K ante el mismo error (0,1 m)
subplot(2,2,4);
bar([res(1).K; res(2).K]'); grid on
set(gca,'XTickLabel',{'k_1','k_2','k_3','k_4'}); legend(nombres);
title('K final: R x100 -> ganancias más pequeñas');
