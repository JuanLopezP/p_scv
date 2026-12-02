% PARAMETROSMPC  Parámetros para probar el MPC fuera del livescript.
% Son los MISMOS valores que proyecto_scv.mlx (vehículo + bloque E3).
% En el livescript basta con añadir el bloque "MPC" del final.

p = struct();
% Vehículo (proyecto_scv.mlx, "Parámetros del vehículo")
p.m = 230;  p.g = 9.81;  p.rho = 1.225;  p.Cd = 1.0;  p.Af = 1.1;  p.fr = 0.022;
p.Fx_drive_max = 2500;  p.Fx_brake_max = 5000;  p.theta = 0;
p.mu_t = 1.5;  p.mu_d = 0.95*p.mu_t;
p.ld = 0.765;  p.lt = 0.765;  p.Iz = 130;  p.Cad = 35000;  p.Cat = 50000;
% E3 (autocross)
p.Ld0 = 2;  p.kLd = 0.3;  p.delta_max = 0.5;     % PP y tope de volante
p.k_st = 5;  p.ks_st = 1;                         % Stanley
p.v_set = 7;  p.dt = 0.002;  p.Kp_v = 800;  p.Ki_v = 200;

% ---- LQR (bloque nuevo; todo opcional: si no está, se usan estos defectos)
p.elegir_modelo = 3;               % 1 PP, 2 Stanley, 3 LQR, 4 MPC
p.lqr.Q = diag([1/0.10^2, 1/1.0^2, 1/0.10^2, 1/1.0^2]);   % Bryson
p.lqr.R = 1/p.delta_max^2;
p.lqr.v_tabla = 2:0.5:16;          % rejilla de gain scheduling [m/s]
p.lqr.usar_ff = true;              % prealimentación por curvatura
p.lqr.nSuav   = 5;                 % suavizado de kappa (puntos)

% ---- MPC (bloque nuevo; todo opcional: si no está, se usan estos defectos)
p.elegir_modelo = 4;               % 1 PP, 2 Stanley, 3 LQR, 4 MPC
p.mpc.Ts  = 0.05;                  % periodo del MPC [s]
p.mpc.N   = 20;                    % pasos de horizonte (N*Ts = 1 s)
p.mpc.Q   = diag([1/0.10^2, 1/1.0^2, 1/0.10^2, 1/1.0^2]);   % = LQR (Bryson)
p.mpc.R   = 1/p.delta_max^2;       % = LQR
p.mpc.S   = 1/0.05^2;              % suavidad del volante
p.mpc.ddmax = 3.0;                 % velocidad máx. de la dirección [rad/s]
p.mpc.restricciones = true;        % false = MPC sin restricciones + saturación
p.mpc.usar_agarre   = false;       % Nivel 5: |vx*r| <= mu*g (blanda)
p.mpc.solver = 'auto';             % quadprog (MATLAB) / qp (Octave)
