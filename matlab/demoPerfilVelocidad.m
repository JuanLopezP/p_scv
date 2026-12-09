% DEMOPERFILVELOCIDAD  Ensayo del perfil de velocidad en E3 (autocross).
%   Ejecutar desde matlab/. No toca ningún archivo existente.
%   1) Calcula el perfil y lo dibuja junto a la curvatura.
%   2) Corre E3 con velocidad fija (como hasta ahora) y con perfil.
%   3) Imprime la tabla "antes -> después" y guarda las figuras en ../docs/figuras/.

parametrosMPC;                 % vehículo + E3 + MPC (mismos valores que el livescript)
p.elegir_modelo = 4;           % MPC (funciona igual con 1, 2 y 3)

% Ajustes del perfil (si no se ponen, se usan estos mismos por defecto)
p.perfil.eta    = 0.85;        % fracción del agarre lateral en curva
p.perfil.v_max  = 16;          % tope en recta [m/s]
p.perfil.a_fren = 6;           % deceleración planificada [m/s^2]
p.perfil.t_ant  = 0.4;         % anticipación al consultar el perfil [s]

ancho = 3.0;
[centro, cono_izq, cono_der] = generarPista(ancho);
dir0 = atan2(centro(2,2)-centro(1,2), centro(2,1)-centro(1,1));

% ---- 1) Perfil
perfil = perfilVelocidad(centro, p);
fprintf('Pista: %.0f m | kappa máx = %.3f 1/m (R = %.1f m)\n', perfil.L, ...
        max(abs(perfil.kappa)), 1/max(abs(perfil.kappa)));
fprintf('Perfil: v mín = %.1f m/s (curva más cerrada) | v máx = %.1f m/s\n', ...
        min(perfil.v), max(perfil.v));

f1 = figure('Name','PV1 · Perfil de velocidad','Color','w');
subplot(2,1,1);
  plot(perfil.s, abs(perfil.kappa), 'k', 'LineWidth', 1.2); grid on;
  ylabel('|\kappa| [1/m]'); title('Curvatura de la pista');
subplot(2,1,2); hold on; grid on;
  plot(perfil.s, perfil.v_curva, ':', 'Color', [.6 .6 .6], 'LineWidth', 1.2);
  plot(perfil.s, perfil.v, 'b', 'LineWidth', 1.6);
  ylabel('v [m/s]'); xlabel('s [m]');
  legend('paso 1: límite de curva', 'perfil final (con frenadas y aceleraciones)', 'Location', 'best');
  title('Velocidad objetivo a lo largo de la vuelta');

% ---- 2) E3: velocidad fija frente a perfil
vs_fija = [7 8];
res = zeros(numel(vs_fija)+1, 3);   % [t vuelta, e máx, a_y máx]
for i = 1:numel(vs_fija)
    p.v_set = vs_fija(i);
    z0 = [centro(1,1); centro(1,2); dir0; p.v_set*0.5; 0; 0];
    h = simularE3_conTelemetria(z0, p, centro, p.dt);
    res(i,:) = [h.t(end), max(abs(h.ect)), max(abs(h.ay))];
    if i == 1, h_fija = h; end
end
p.v_set = 7;                                           % solo para el arranque (z0)
z0 = [centro(1,1); centro(1,2); dir0; p.v_set*0.5; 0; 0];
h_pf = simularE3_perfil(z0, p, centro, p.dt);
res(end,:) = [h_pf.t(end), max(abs(h_pf.ect)), max(abs(h_pf.ay))];

fprintf('\n| Caso | t vuelta [s] | e_y máx [m] | a_y máx [m/s^2] |\n|---|---|---|---|\n');
for i = 1:numel(vs_fija)
    fprintf('| v fija %d m/s | %.2f | %.2f | %.1f |\n', vs_fija(i), res(i,:));
end
fprintf('| Perfil (eta %.2f, v_max %d) | %.2f | %.2f | %.1f |\n', ...
        p.perfil.eta, p.perfil.v_max, res(end,:));
fprintf('Mejora frente a v fija %d m/s: %.1f s menos (%.0f %%)\n', vs_fija(1), ...
        res(1,1)-res(end,1), 100*(res(1,1)-res(end,1))/res(1,1));

f2 = figure('Name','PV2 · E3 con perfil','Color','w');
subplot(2,1,1); hold on; grid on;
  plot(h_fija.t, h_fija.vx, 'Color', [.6 .6 .6], 'LineWidth', 1.2);
  plot(h_pf.t, h_pf.v_ref, 'b--', 'LineWidth', 1.0);
  plot(h_pf.t, h_pf.vx, 'b', 'LineWidth', 1.4);
  ylabel('v_x [m/s]');
  legend(sprintf('v fija %d m/s', vs_fija(1)), 'consigna del perfil', 'v real con perfil', 'Location', 'best');
  title('E3: velocidad con consigna fija y con perfil');
subplot(2,1,2); hold on; grid on;
  plot(h_fija.t, h_fija.ect, 'Color', [.6 .6 .6], 'LineWidth', 1.2);
  plot(h_pf.t, h_pf.ect, 'b', 'LineWidth', 1.2);
  ylabel('e_y [m]'); xlabel('t [s]');
  legend(sprintf('v fija %d m/s', vs_fija(1)), 'perfil', 'Location', 'best');
  title('Error lateral');

f3 = figure('Name','PV3 · Pista coloreada por velocidad','Color','w'); hold on; axis equal; grid on;
  plot(cono_izq(:,1), cono_izq(:,2), 'o', 'Color', [0 .3 .8], 'MarkerSize', 2);
  plot(cono_der(:,1), cono_der(:,2), 'o', 'Color', [.9 .8 0], 'MarkerSize', 2);
  scatter(h_pf.X(1:20:end), h_pf.Y(1:20:end), 12, h_pf.vx(1:20:end), 'filled');
  colormap(jet); cb = colorbar; ylabel(cb, 'v_x [m/s]');
  xlabel('X [m]'); ylabel('Y [m]'); title('E3 con perfil: dónde frena y dónde acelera');

% ---- 3) Guardar figuras (si existe la carpeta)
if exist('../docs/figuras', 'dir') && exist('exportgraphics', 'file')
    nombres = {'PV1_perfil', 'PV2_E3_perfil', 'PV3_pista_velocidad'};
    figs = [f1 f2 f3];
    for k = 1:3
        exportgraphics(figs(k), ['../docs/figuras/' nombres{k} '.png'], 'Resolution', 150);
    end
    fprintf('Figuras guardadas en ../docs/figuras/ (PV1, PV2, PV3)\n');
end
