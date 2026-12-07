function [Ad, Bd, Ed, A, B, E] = modeloErrores(vx, p, Ts)
% MODELOERRORES  Modelo interno del controlador: bicicleta LINEAL escrita en
% errores respecto a la trayectoria, en continuo y discretizado.
%
%   [Ad, Bd, Ed, A, B, E] = modeloErrores(vx, p, Ts)
%
%   Estado    x = [e_y; de_y; e_psi; de_psi]
%               e_y    : error lateral del CG (>0 si el coche está a la IZQUIERDA
%                        de la trayectoria, misma convención que errorLateral)
%               e_psi  : error de rumbo = psi - psi_ref
%               de_y, de_psi : sus derivadas
%   Entrada   u = delta (ángulo de la dirección, rad, >0 gira a la izquierda)
%   Perturb.  w = dpsi_ref = vx*kappa (giro que "pide" la pista, rad/s)
%
%   Continuo:  dx/dt   = A x + B delta + E dpsi_ref
%   Discreto:  x(k+1)  = Ad x(k) + Bd delta(k) + Ed dpsi_ref(k)   (periodo Ts)
%
% DE DÓNDE SALE (apuntes §3.3; Tema 2.2 diap. 28; Rajamani 2012, §2.5):
%  1) Bicicleta lineal en [vy, r] = la MISMA física que pasoDinamico pero con
%     neumático lineal sin saturar y vx constante:
%        m (dvy + vx r) = Fyd + Fyt ,   Iz dr = ld Fyd - lt Fyt
%        Fyd = Cad (delta - (vy + ld r)/vx) ,  Fyt = Cat (-(vy - lt r)/vx)
%  2) Cambio de variables a errores (ángulos pequeños):
%        de_y   = vy + vx e_psi      ->  vy = de_y - vx e_psi
%        de_psi = r - dpsi_ref       ->  r  = de_psi + dpsi_ref
%     Al sustituir en (1) aparecen A, B y E (la E recoge el término dpsi_ref).
%
% QUÉ NO ESTÁ EN ESTE MODELO (y sí en pasoDinamico): saturación mu*Fz de los
% neumáticos, vx variable, resistencias longitudinales. Por eso es un modelo
% "interno" del controlador, no la planta. Fuera de la zona lineal miente.

    if nargin < 3, Ts = p.dt; end
    vx = max(vx, 1.0);              % igual que vx_c de pasoDinamico: evita 1/0

    m  = p.m;   Iz = p.Iz;
    ld = p.ld;  lt = p.lt;
    Cd = p.Cad; Ct = p.Cat;         % rigidez de deriva POR EJE (N/rad)

    % ---- Matrices en continuo (filas 2 y 4 = las de la diap. 28 del Tema 2.2)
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

    % ---- Discretización exacta con retención de orden cero (ZOH)
    % Se supone delta y dpsi_ref constantes durante Ts (así actúa un
    % controlador digital). Truco de la matriz aumentada:
    %   expm([A Bt; 0 0]*Ts) = [Ad Bdt; 0 I]
    % Con Ts = 0,002 s da prácticamente lo mismo que Euler (Ad = I + A Ts,
    % Bd = B Ts), pero sigue siendo correcto si el MPC usa Ts = 0,02–0,05 s.
    n  = 4;
    Bt = [B E];
    M  = expm([A Bt; zeros(2, n+2)] * Ts);
    Ad = M(1:n, 1:n);
    Bd = M(1:n, n+1);
    Ed = M(1:n, n+2);
end
