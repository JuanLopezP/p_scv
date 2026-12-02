% PRUEBANIVEL3_MPCVSLQR  Prueba de cordura del MPC SIN restricciones.
% Teoría: con S = 0, coste terminal P = el de Riccati y curvatura CONSTANTE
% en todo el horizonte, el primer movimiento del MPC es EXACTAMENTE el LQR
% con prealimentación:   delta_0 = us*kappa - K (x0 - xs*kappa)
% (el coste terminal P "resume" el resto del horizonte infinito).
% Si la curvatura CAMBIA dentro del horizonte, el MPC ya no coincide: es la
% previsión (anticipación) que el LQR no tiene. Caso 3: el coche va
% perfecto por una recta; el LQR no hace nada (delta = 0) y el MPC ya
% empieza a girar porque 've' la curva que viene.

parametrosMPC;
Ts = 0.05;  N = 20;  v = 9;
[Ad, Bd, Ed, A, B, E] = modeloErrores(v, p, Ts);
Q = p.mpc.Q;  R = p.mpc.R;
[K, P] = calcularLQR(Ad, Bd, Q, R);
[Phi, Gam, Lam] = matricesPrediccion(Ad, Bd, Ed, N);
[xs, us] = equilibrioCurva(A, B, E, v);
pred = struct('Phi',Phi,'Gam',Gam,'Lam',Lam);
lim  = struct('restricciones', false);
x0 = [0.3; -0.2; 0.05; 0.1];

for caso = 1:3
    xi = x0;
    if caso == 1, kap = 0.05*ones(N+1,1);  txt = 'kappa constante (R = 20 m)';
    elseif caso == 2, kap = [zeros(8,1); 0.05*ones(N-7,1)];  txt = 'recta -> curva a 0,4 s';
    else, kap = [zeros(8,1); 0.05*ones(N-7,1)];  xi = zeros(4,1);  txt = 'idem, sobre la línea (x0=0)';
    end
    pes = struct('Q',Q,'P',P,'R',R,'S',0,'rho',0);
    [H, f] = construirQP_MPC(pred, xi, v*kap(1:N), kron(kap(2:N+1), xs), us*kap(1:N), 0, pes, lim);
    U = -H\f;
    d_lqr = us*kap(1) - K*(xi - xs*kap(1));
    fprintf('%-28s  MPC delta_0 = %+.5f  LQR+ff = %+.5f  dif = %.1e rad\n', txt, U(1), d_lqr, abs(U(1)-d_lqr));
end
% Con N grande y P = Q (sin coste terminal) también converge al LQR:
for Nl = [5 20 80]
    [Phi, Gam, Lam] = matricesPrediccion(Ad, Bd, Ed, Nl);
    pes = struct('Q',Q,'P',Q,'R',R,'S',0,'rho',0);
    kap = 0.05*ones(Nl+1,1);
    [H, f] = construirQP_MPC(struct('Phi',Phi,'Gam',Gam,'Lam',Lam), x0, v*kap(1:Nl), ...
                             kron(kap(2:end), xs), us*kap(1:Nl), 0, pes, lim);
    U = -H\f;
    fprintf('Sin coste terminal, N = %3d: delta_0 = %+.5f (LQR %+.5f)\n', Nl, U(1), us*kap(1) - K*(x0 - xs*kap(1)));
end