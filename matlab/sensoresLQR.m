% SENSORESLQR  Paso 3 del cierre: LQR con sensores reales (GPS + IMU) y el EKF
% de la P5, en lugar del estado perfecto. Pista E3, sin obstáculo.
% Parámetros de sensores y EKF: los de la sección E5 del livescript.
% Casos: PP, Stanley, LQR final; y LQR con v_y "perfecta" para medir cuánto
% pierde por no estimar v_y (el EKF de la P5 da v_y = 0).
% Mismo ruido para todos (semilla fija). El error se mide con la posición REAL.
% Salidas: figuras_sensores/SE1_ey_8ms.png, SE2_delta_8ms.png, tabla_sensores.md

if ~exist('p','var') || ~isfield(p,'Cad'), parametrosLQR; end
% ---- Sensores y EKF (sección E5 de proyecto_scv.mlx)
p.gps_sigma = 0.5;  p.acc_sigma = 0.2;  p.gyro_sigma = 0.01;
p.gps_cada = 25;    p.gps_corte = [];   p.gyro_bias = 0;
p.Q = diag([0.02, 0.02, 0.005, 0.10].^2);
p.R = diag([p.gps_sigma, p.gps_sigma].^2);

carpeta = 'figuras_sensores';  if ~exist(carpeta,'dir'), mkdir(carpeta); end
[centro] = generarPista(3.0);
dir0  = atan2(centro(2,2)-centro(1,2), centro(2,1)-centro(1,1));
pista = prepararPista(centro, 5);

casos = {'Pure Pursuit',1,false; 'Stanley',2,false; 'LQR final',3,false; 'LQR (v_y real)',3,true};
vs = [7 8];  H = cell(size(casos,1), numel(vs));
fid = fopen(fullfile(carpeta,'tabla_sensores.md'),'w');
fprintf(fid,'| Controlador | v [m/s] | e medio [m] | e máx [m] | rms dδ/dt [rad/s] | δ sat. [%%] | error EKF medio [m] |\n|---|---|---|---|---|---|---|\n');
for ic = 1:size(casos,1)
  for iv = 1:numel(vs)
    v = vs(iv);
    q = p;  q.v_set = v;  q.elegir_modelo = casos{ic,2};  q.lqr.nivel = 4;  q.usar_vy_real = casos{ic,3};
    try, rng(1); catch, randn('state',1); end          % mismo ruido en todos los casos
    z0 = [centro(1,1); centro(1,2); dir0; 0.5*v; 0; 0];
    h  = simularE3_estimado(z0, q, centro, q.dt);
    e = zeros(size(h.t));
    for k = 1:numel(h.t)
      est = struct('X',h.X(k),'Y',h.Y(k),'psi',h.psi(k),'vx',0,'vy',0,'r',0);
      xe = erroresSeguimiento(est, pista);  e(k) = xe(1);
    end
    h.e = e;  H{ic,iv} = h;  k2 = h.t > 2;
    dd = diff(h.delta(k2))/q.dt;
    sat = 100*mean(abs(h.delta(k2)) >= q.delta_max - 1e-9);
    eekf = mean(hypot(h.X(k2)-h.Xh(k2), h.Y(k2)-h.Yh(k2)));
    fprintf('%-15s %d m/s | e med %.3f | e máx %.3f | dd rms %6.2f | sat %4.1f %% | EKF %.2f m | vuelta %.1f s\n', ...
        casos{ic,1}, v, mean(abs(e(k2))), max(abs(e(k2))), sqrt(mean(dd.^2)), sat, eekf, h.t(end));
    fprintf(fid,'| %s | %d | %.3f | %.3f | %.2f | %.1f | %.2f |\n', strrep(casos{ic,1},'_',''), ...
        v, mean(abs(e(k2))), max(abs(e(k2))), sqrt(mean(dd.^2)), sat, eekf);
  end
end
fclose(fid);

cl = [0.85 0.33 0.10; 0.47 0.67 0.19; 0 0.45 0.74; 0.49 0.18 0.56];
for fig = 1:2
  f = figure('Color','w','Position',[50 50 1000 420]); hold on; grid on
  for ic = 1:size(casos,1)
    h = H{ic,2};
    if fig == 1, y = h.e; else, y = h.delta; end
    plot(h.t, y, 'Color', cl(ic,:), 'LineWidth', 1.0);
  end
  legend(casos(:,1),'Location','best'); xlabel('t [s]');
  if fig == 1
    ylabel('e_y real [m]'); title('E3 a 8 m/s con estado estimado (EKF de la P5)');
    print(f, fullfile(carpeta,'SE1_ey_8ms.png'), '-dpng','-r150');
  else
    ylabel('\delta [rad]'); title('Volante a 8 m/s con estado estimado (EKF de la P5)');
    print(f, fullfile(carpeta,'SE2_delta_8ms.png'), '-dpng','-r150');
  end
end
