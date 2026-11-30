% ROBUSTEZLQR  Paso 2 del cierre: ¿aguanta el LQR si el coche real no es
% exactamente como el modelo con el que se diseñó?
% El controlador usa siempre los parámetros NOMINALES (p). La planta
% (pasoDinamico) usa parámetros alterados. PP y Stanley se prueban igual
% como referencia (no usan modelo, pero la planta les cambia igual).
% Casos: nominal; rigidez de deriva C_ad y C_at x0,8 y x1,2; masa e inercia
% x1,2 (piloto/lastre); agarre mu x0,8 (pista peor).
% Salidas: figuras_robustez/RB1_emax.png, RB2_ey_8ms_LQR.png, tabla_robustez.md

if ~exist('p','var') || ~isfield(p,'Cad'), parametrosLQR; end
carpeta = 'figuras_robustez';  if ~exist(carpeta,'dir'), mkdir(carpeta); end
[centro] = generarPista(3.0);
dir0  = atan2(centro(2,2)-centro(1,2), centro(2,1)-centro(1,1));
pista = prepararPista(centro, 5);

pert = {'nominal',      @(q) q;
        'C_\alpha x0,8', @(q) setfield(setfield(q,'Cad',0.8*q.Cad),'Cat',0.8*q.Cat);
        'C_\alpha x1,2', @(q) setfield(setfield(q,'Cad',1.2*q.Cad),'Cat',1.2*q.Cat);
        'm, I_z x1,2',   @(q) setfield(setfield(q,'m',1.2*q.m),'Iz',1.2*q.Iz);
        '\mu x0,8',      @(q) setfield(setfield(q,'mu_t',0.8*q.mu_t),'mu_d',0.8*q.mu_d)};
ctrls = {'Pure Pursuit',1; 'Stanley',2; 'LQR final',3};
vs = [7 8];
E = nan(size(pert,1), size(ctrls,1), numel(vs));
H = cell(size(pert,1), numel(vs));                 % historiales del LQR

fid = fopen(fullfile(carpeta,'tabla_robustez.md'),'w');
fprintf(fid,'| Planta | v [m/s] | e máx PP [m] | e máx Stanley [m] | e máx LQR [m] | a_y máx LQR [g] |\n|---|---|---|---|---|---|\n');
for ip = 1:size(pert,1)
  for iv = 1:numel(vs)
    v = vs(iv);  ay_lqr = NaN;
    for ic = 1:size(ctrls,1)
      q = p;  q.v_set = v;  q.elegir_modelo = ctrls{ic,2};  q.lqr.nivel = 4;
      qp = pert{ip,2}(q);
      z0 = [centro(1,1); centro(1,2); dir0; 0.5*v; 0; 0];
      h  = simularE3_robusto(z0, q, qp, centro, q.dt);
      e = zeros(size(h.t));
      for k = 1:numel(h.t)
        est = struct('X',h.X(k),'Y',h.Y(k),'psi',h.psi(k),'vx',0,'vy',0,'r',0);
        xe = erroresSeguimiento(est, pista);  e(k) = xe(1);
      end
      k2 = h.t > 2;  E(ip,ic,iv) = max(abs(e(k2)));
      if ic == 3, h.e = e; H{ip,iv} = h; ay_lqr = max(abs(h.ay(k2)))/q.g; end
    end
    fprintf('%-14s %d m/s | PP %.3f | Stanley %.3f | LQR %.4f | a_y LQR %.2f g\n', ...
      strrep(strrep(pert{ip,1},'\alpha','a'),'\mu','mu'), v, E(ip,:,iv), ay_lqr);
    fprintf(fid,'| %s | %d | %.3f | %.3f | %.4f | %.2f |\n', ...
      strrep(strrep(strrep(pert{ip,1},'\alpha','α'),'\mu','μ'),'_',''), v, E(ip,:,iv), ay_lqr);
  end
end
fclose(fid);

% ---- RB1: error máximo por caso, controlador y velocidad (escala log)
f = figure('Color','w','Position',[50 50 1200 430]);
mk = {'o','s','d'};  cl = [0.85 0.33 0.10; 0.47 0.67 0.19; 0 0.45 0.74];
for iv = 1:2
  subplot(1,2,iv); hold on; grid on
  for ic = 1:3
    semilogy(1:size(pert,1), E(:,ic,iv), ['-' mk{ic}], 'Color', cl(ic,:), ...
             'MarkerFaceColor', cl(ic,:), 'LineWidth', 1.2);
  end
  set(gca,'YScale','log','XTick',1:size(pert,1),'XTickLabel',pert(:,1));
  xlim([0.5 size(pert,1)+0.5]); ylim([1e-3 2]);
  ylabel('e_y máx [m]'); title(sprintf('Robustez a %d m/s (controlador con modelo nominal)', vs(iv)));
  legend(ctrls(:,1),'Location','southeast');
end
print(f, fullfile(carpeta,'RB1_emax.png'), '-dpng','-r150');

% ---- RB2: e_y del LQR a 8 m/s con cada planta
f = figure('Color','w','Position',[50 50 1000 420]); hold on; grid on
for ip = 1:size(pert,1), h = H{ip,2}; plot(h.t, h.e, 'LineWidth', 1.1); end
legend(pert(:,1),'Location','best'); xlabel('t [s]'); ylabel('e_y [m]');
title('LQR final a 8 m/s con planta distinta del modelo de diseño');
print(f, fullfile(carpeta,'RB2_ey_8ms_LQR.png'), '-dpng','-r150');
