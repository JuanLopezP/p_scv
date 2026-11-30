% COMPARATIVAE3  PP vs Stanley vs LQR final en el ensayo E3 (autocross).
% No modifica ningún controlador ni el simulador: solo cambia
% p.elegir_modelo (1 PP, 2 Stanley, 3 LQR) y p.v_set antes de cada vuelta.
% LQR final = nivel 4 (controlLateralLQR: K(v) + prealimentación + ZOH).
%
% Salidas (carpeta 'figuras_comparativa'):
%   C1_trayectoria_8ms.png   pista, conos y trayectoria de los 3 a 8 m/s (+ zoom)
%   C2_error_7ms.png         error lateral e_y(t) a 7 m/s
%   C3_error_8ms.png         error lateral e_y(t) a 8 m/s
%   C4_volante_8ms.png       ángulo de dirección delta(t) a 8 m/s
%   C5_metricas_vs_v.png     error máx., a_y máx. y suavidad del volante vs v
%   tabla_comparativa.md     tabla de métricas a 7, 8, 9 y 10 m/s
%
% Error lateral "real": se mide con erroresSeguimiento (pista interpolada),
% igual para los tres controladores, para que la comparación sea justa.
% Requisitos: p (livescript o parametrosLQR), simularE3_conDelta, generarPista,
% controlLateral y los .m del LQR.

if ~exist('p','var') || ~isfield(p,'Cad'), parametrosLQR; end
carpeta = 'figuras_comparativa';  if ~exist(carpeta,'dir'), mkdir(carpeta); end
[centro, cono_izq, cono_der] = generarPista(3.0);
dir0  = atan2(centro(2,2)-centro(1,2), centro(2,1)-centro(1,1));
pista = prepararPista(centro, 5);

casos  = {'Pure Pursuit',1; 'Stanley',2; 'LQR final',3};
cols   = [0.85 0.33 0.10; 0.47 0.67 0.19; 0.00 0.45 0.74];
vs     = [7 8 9 10];
M      = nan(numel(casos), numel(vs), 5);   % emax, emed, ay, dd/dt, t vuelta
H      = cell(numel(casos), numel(vs));

fid = fopen(fullfile(carpeta,'tabla_comparativa.md'),'w');
fprintf(fid,'| Controlador | v [m/s] | e medio [m] | e máx [m] | t vuelta [s] | a_y máx [g] | δ sat. [%%] | máx dδ/dt [rad/s] |\n');
fprintf(fid,'|---|---|---|---|---|---|---|---|\n');
for ic = 1:size(casos,1)
  for iv = 1:numel(vs)
    v = vs(iv);
    q = p;  q.v_set = v;  q.elegir_modelo = casos{ic,2};  q.lqr.nivel = 4;
    z0 = [centro(1,1); centro(1,2); dir0; 0.5*v; 0; 0];
    h  = simularE3_conDelta(z0, q, centro, q.dt);
    e = zeros(size(h.t));
    for k = 1:numel(h.t)
      est = struct('X',h.X(k),'Y',h.Y(k),'psi',h.psi(k),'vx',0,'vy',0,'r',0);
      xe = erroresSeguimiento(est, pista);  e(k) = xe(1);
    end
    h.e = e;  H{ic,iv} = h;
    k2  = h.t > 2;                                   % descarta el arranque
    emed = mean(abs(e(k2)));  emax = max(abs(e(k2)));
    ay   = max(abs(h.ay(k2)))/q.g;
    sat  = 100*mean(abs(h.delta(k2)) >= q.delta_max - 1e-9);
    dd   = max(abs(diff(h.delta(k2))))/q.dt;
    M(ic,iv,:) = [emax emed ay dd h.t(end)];
    fprintf('%-12s %2d m/s | e med %.3f | e máx %.3f | %5.1f s | %.2f g | sat %4.1f %% | %6.1f rad/s\n', ...
            casos{ic,1}, v, emed, emax, h.t(end), ay, sat, dd);
    fprintf(fid,'| %s | %d | %.3f | %.3f | %.1f | %.2f | %.1f | %.1f |\n', ...
            casos{ic,1}, v, emed, emax, h.t(end), ay, sat, dd);
  end
end
fclose(fid);

% ---- C1: trayectorias a 8 m/s (vista general + zoom en la curva más cerrada)
iv8 = find(vs==8);
f = figure('Color','w','Position',[50 50 1200 500]);
for sp = 1:2
  subplot(1,2,sp); hold on; axis equal; grid on
  plot(cono_izq(:,1),cono_izq(:,2),'.','Color',[1 0.6 0],'MarkerSize',6);
  plot(cono_der(:,1),cono_der(:,2),'.','Color',[0 0.3 1],'MarkerSize',6);
  plot(centro(:,1),centro(:,2),'k:');
  for ic = 1:3
    h = H{ic,iv8}; plot(h.X, h.Y, 'Color', cols(ic,:), 'LineWidth', 1.3);
  end
  xlabel('X [m]'); ylabel('Y [m]');
end
subplot(1,2,1); title('E3 a 8 m/s: trayectorias');
legend([{'conos izq.','conos der.','línea central'}, casos(:,1)'],'Location','southoutside','Orientation','horizontal');
[~, ik] = max(abs(pista.kappa));                     % curva más cerrada
subplot(1,2,2); xlim(centro(ik,1)+[-6 6]); ylim(centro(ik,2)+[-6 6]);
title('Zoom en la curva más cerrada');
print(f, fullfile(carpeta,'C1_trayectoria_8ms.png'), '-dpng', '-r150');

% ---- C2/C3: error lateral a 7 y 8 m/s
for vv = [7 8]
  iv = find(vs==vv);
  f = figure('Color','w','Position',[50 50 1000 450]); hold on; grid on
  for ic = 1:3, h = H{ic,iv}; plot(h.t, h.e, 'Color', cols(ic,:), 'LineWidth', 1.2); end
  xlabel('t [s]'); ylabel('e_y [m]'); legend(casos(:,1),'Location','best');
  title(sprintf('Error lateral en E3 a %d m/s', vv));
  print(f, fullfile(carpeta, sprintf('C%d_error_%dms.png', vv-5, vv)), '-dpng', '-r150');
end

% ---- C4: volante a 8 m/s
f = figure('Color','w','Position',[50 50 1000 450]); hold on; grid on
for ic = 1:3, h = H{ic,iv8}; plot(h.t, h.delta, 'Color', cols(ic,:), 'LineWidth', 1.1); end
plot(xlim, p.delta_max*[1 1], 'k--', 'HandleVisibility','off');
plot(xlim,-p.delta_max*[1 1], 'k--', 'HandleVisibility','off');
xlabel('t [s]'); ylabel('\delta [rad]'); legend(casos(:,1),'Location','best');
title('Ángulo de dirección en E3 a 8 m/s');
print(f, fullfile(carpeta,'C4_volante_8ms.png'), '-dpng', '-r150');

% ---- C5: métricas frente a la velocidad
f = figure('Color','w','Position',[50 50 1200 400]);
tit = {'Error lateral máximo [m]','a_y máxima [g]','Máx. d\delta/dt [rad/s]'};
idx = [1 3 4];
for s = 1:3
  subplot(1,3,s); hold on; grid on
  for ic = 1:3
    plot(vs, squeeze(M(ic,:,idx(s))), '-o', 'Color', cols(ic,:), 'LineWidth', 1.3, ...
         'MarkerFaceColor', cols(ic,:));
  end
  xlabel('v_{set} [m/s]'); title(tit{s});
  if s == 1, set(gca,'YScale','log'); legend(casos(:,1),'Location','northwest'); end
  if s == 2, plot(vs, p.mu_t*ones(size(vs)), 'k--', 'HandleVisibility','off'); end
end
print(f, fullfile(carpeta,'C5_metricas_vs_v.png'), '-dpng', '-r150');
