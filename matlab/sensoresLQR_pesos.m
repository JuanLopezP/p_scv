% SENSORESLQR_PESOS  Complemento del paso 3: LQR con EKF a 8 m/s y pesos más suaves.
% Con el estado estimado, la K de Bryson satura el volante; aquí se ve cuánto hay que suavizarla.
parametrosLQR;
p.gps_sigma = 0.5;  p.acc_sigma = 0.2;  p.gyro_sigma = 0.01; p.gps_cada = 25; p.gps_corte = []; p.gyro_bias = 0;
p.Q = diag([0.02, 0.02, 0.005, 0.10].^2); p.R = diag([p.gps_sigma, p.gps_sigma].^2);
[centro] = generarPista(3.0); dir0 = atan2(centro(2,2)-centro(1,2), centro(2,1)-centro(1,1)); pista = prepararPista(centro,5);
Q0 = diag([1/0.10^2, 1, 1/0.10^2, 1]); R0 = 1/p.delta_max^2;
C = {'R x10',Q0,10*R0; 'R x100',Q0,100*R0; 'R x1000',Q0,1000*R0; 'ey 0.5m, epsi 0.2rad',diag([1/0.5^2,1,1/0.2^2,1]),R0; 'ey 0.5 + R x10',diag([1/0.5^2,1,1/0.2^2,1]),10*R0};
for i=1:size(C,1)
  q=p; q.v_set=8; q.elegir_modelo=3; q.lqr.nivel=4; q.lqr.Q=C{i,2}; q.lqr.R=C{i,3}; q.usar_vy_real=false;
  try, rng(1); catch, randn('state',1); end
  h=simularE3_estimado([centro(1,1);centro(1,2);dir0;4;0;0], q, centro, q.dt);
  e=zeros(size(h.t)); for k=1:numel(h.t), xe=erroresSeguimiento(struct('X',h.X(k),'Y',h.Y(k),'psi',h.psi(k),'vx',0,'vy',0,'r',0),pista); e(k)=xe(1); end
  k2=h.t>2; dd=diff(h.delta(k2))/q.dt;
  [Ad,Bd]=modeloErrores(8,q,q.dt); K=calcularLQR(Ad,Bd,C{i,2},C{i,3});
  fprintf('%-22s K=[%5.2f %5.3f %5.2f %5.3f] | e med %.3f | e máx %.3f | dd rms %6.2f | sat %4.1f %%\n', C{i,1}, K, mean(abs(e(k2))), max(abs(e(k2))), sqrt(mean(dd.^2)), 100*mean(abs(h.delta(k2))>=0.5-1e-9));
end
