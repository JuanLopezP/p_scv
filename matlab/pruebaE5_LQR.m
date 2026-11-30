% PRUEBAE5_LQR  E5 completo (EKF + obstáculo + frenado TTC) con PP, Stanley y
% LQR, este último con R normal (Bryson) y "menos obediente" (R x 1000).
% Parámetros: los de la sección E5 del livescript.
parametrosLQR;
p.d0 = 6; p.h = 1.5; p.Kv = 1.5; p.Kg = 0.4; p.Kd = 1.0; p.jerk_max = 30;
p.Ld0 = 2.0; p.kLd = 0.3; p.delta_max = 0.5;
p.gps_sigma = 0.5; p.acc_sigma = 0.2; p.gyro_sigma = 0.01; p.gps_cada = 25;
p.gps_corte = []; p.gyro_bias = 0;
p.Q = diag([0.02, 0.02, 0.005, 0.10].^2); p.R = diag([p.gps_sigma, p.gps_sigma].^2);
p.ttc_umbral = 2.0; p.v_set = 8; p.dt = 0.002;
[centro, cono_izq, cono_der] = generarPista(3.0);
idx_obs = round(size(centro,1)*0.14);
obst.X = centro(idx_obs,1);  obst.Y = centro(idx_obs,2);
dir0 = atan2(centro(2,2)-centro(1,2), centro(2,1)-centro(1,1));
z0 = [centro(1,1); centro(1,2); dir0; 0; 0; 0];
casos = {'PP',1,NaN; 'Stanley',2,NaN; 'LQR R normal',3,1; 'LQR R x1000',3,1000};
for i = 1:size(casos,1)
  q = p;  q.elegir_modelo = casos{i,2};
  if ~isnan(casos{i,3}), q.lqr.R = casos{i,3}/q.delta_max^2; end
  try, rng(1); catch, randn('state',1); end
  h = simularE5(z0, q, centro, obst, q.dt);
  k2 = h.t > 2;  dd = diff(h.delta(k2))/q.dt;
  fprintf('%-13s | e máx %.3f m | e medio %.3f | sat %4.1f %% | rms dd %5.1f | parada a %.1f m del obstáculo\n', ...
    casos{i,1}, max(abs(h.ect(k2))), mean(abs(h.ect(k2))), 100*mean(abs(h.delta(k2))>=0.5-1e-9), ...
    sqrt(mean(dd.^2)), h.d_obs(end));
end
