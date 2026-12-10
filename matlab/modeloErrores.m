function [Ad, Bd, Ed, A, B, E] = modeloErrores(vx, p, Ts)
% MODELOERRORES  Modelo interno del LQR y del MPC: bicicleta lineal en errores.
%   [Ad, Bd, Ed, A, B, E] = modeloErrores(vx, p, Ts)
%   x = [e_y; de_y; e_psi; de_psi]   u = delta   w = vx*kappa (giro que pide la pista)
%   Continuo:  dx/dt = A x + B delta + E w
%   Discreto:  x(k+1) = Ad x(k) + Bd delta(k) + Ed w(k)
% Sale de la misma bicicleta de pasoDinamico, pero con neumático lineal sin
% saturar y vx constante, escrita en errores respecto a la pista.
% No tiene la saturación del neumático ni vx variable. Por eso es el modelo
% del controlador, no la planta, y fuera de la zona lineal se equivoca.

    if nargin < 3, Ts = p.dt; end
    vx = max(vx, 1.0);              % igual que vx_c de pasoDinamico, evita dividir por 0

    m  = p.m;   Iz = p.Iz;
    ld = p.ld;  lt = p.lt;
    Cd = p.Cad; Ct = p.Cat;         % rigidez de deriva POR EJE (N/rad)

    % ---- Matrices en continuo (filas 2 y 4 como en el Tema 2.2, diap. 28)
    a22 = -(Cd + Ct)/(m*vx);
    a23 =  (Cd + Ct)/m;
    a24 = (-Cd*ld + Ct*lt)/(m*vx);
    a42 = -(Cd*ld - Ct*lt)/(Iz*vx);
    a43 =  (Cd*ld - Ct*lt)/Iz;
    a44 = -(Cd*ld^2 + Ct*lt^2)/(Iz*vx);

    A = [0   1    0    0;
         0  a22  a23  a24;
         0   0    0    1;
         0  a42  a43  a44];

    B = [0; Cd/m; 0; Cd*ld/Iz];

    E = [0; (-Cd*ld + Ct*lt)/(m*vx) - vx; 0; -(Cd*ld^2 + Ct*lt^2)/(Iz*vx)];

    % ---- Discretización exacta (ZOH): delta y w constantes durante Ts
    % expm([A Bt; 0 0]*Ts) = [Ad Bdt; 0 I]
    % Con Ts = 2 ms da casi lo mismo que Euler, pero vale también con Ts = 50 ms (MPC).
    n  = 4;
    Bt = [B E];
    M  = expm([A Bt; zeros(2, n+2)] * Ts);
    Ad = M(1:n, 1:n);
    Bd = M(1:n, n+1);
    Ed = M(1:n, n+2);
end
