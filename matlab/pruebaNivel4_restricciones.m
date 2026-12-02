% PRUEBANIVEL4_RESTRICCIONES  Qué cambia al meter las restricciones en el QP.
% Caso: coche MUY desviado (1 m a la izquierda), 9 m/s, en recta.
% Se compara:
%   (A) MPC sin restricciones y luego saturar delta (lo que hace tu LQR)
%   (B) MPC con |delta| <= delta_max y |d delta| <= ddmax*Ts DENTRO del QP
% Lo importante no es solo delta_0: es que (B) REPLANIFICA el resto del plan
% sabiendo que no puede girar más, y (A) no.

parametrosMPC;
Ts = 0.05;  N = 20;  v = 9;
[Ad, Bd, Ed, A, B, E] = modeloErrores(v, p, Ts);
Q = p.mpc.Q;  R = p.mpc.R;  S = p.mpc.S;
[~, P] = calcularLQR(Ad, Bd, Q, R);
[Phi, Gam, Lam] = matricesPrediccion(Ad, Bd, Ed, N);
pred = struct('Phi',Phi,'Gam',Gam,'Lam',Lam);
pes  = struct('Q',Q,'P',P,'R',R,'S',S,'rho',0);
x0 = [1.0; 0; 0; 0];                 % 1 m desviado, sin error de rumbo
W = zeros(N,1);  Xref = zeros(4*N,1);  Uref = zeros(N,1);  u_prev = 0;

% (A) sin restricciones + saturación a posteriori
limA = struct('restricciones', false);
[H, f] = construirQP_MPC(pred, x0, W, Xref, Uref, u_prev, pes, limA);
UA = -H\f;
UA_sat = max(min(UA, p.delta_max), -p.delta_max);

% (B) con restricciones dentro del QP
limB = struct('restricciones', true, 'dmax', p.delta_max, 'ddmax', p.mpc.ddmax, ...
              'Ts', Ts, 'usar_agarre', false);
[H, f, Ain, bin] = construirQP_MPC(pred, x0, W, Xref, Uref, u_prev, pes, limB);
[UB, info] = resolverQP(H, f, Ain, bin);

dd = p.mpc.ddmax*Ts;
fprintf('Solver usado: %s (ok = %d)\n', info.metodo, info.ok);
fprintf('Límite por paso: |delta| <= %.2f rad, |cambio| <= %.2f rad (= %.1f rad/s)\n', p.delta_max, dd, p.mpc.ddmax);
fprintf('\n paso | (A) sin restr. | (A) saturado | (B) con restr.\n');
for i = 1:8
    fprintf('  %2d  |    %+7.3f     |   %+7.3f    |   %+7.3f\n', i-1, UA(i), UA_sat(i), UB(i));
end
fprintf('\nMáx. cambio entre pasos:  (A) sat. %.3f rad   (B) %.3f rad\n', ...
        max(abs(diff([u_prev; UA_sat]))), max(abs(diff([u_prev; UB]))));
% Predicción de e_y con cada plan (modelo interno)
XA = Phi*x0 + Gam*UA_sat;  XB = Phi*x0 + Gam*UB;
fprintf('e_y predicho al final del horizonte: (A) %.3f m   (B) %.3f m\n', XA(end-3), XB(end-3));
