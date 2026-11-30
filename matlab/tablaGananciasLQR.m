function tabla = tablaGananciasLQR(p)
% TABLAGANANCIASLQR  Gain scheduling: calcula K y la ganancia de prealimentación
% para una rejilla de velocidades. Se llama UNA vez (primer paso del control).
%
%   tabla = tablaGananciasLQR(p)
%
%   tabla.v   : nv x 1, velocidades de la rejilla [m/s]
%   tabla.K   : nv x 4, ganancia LQR para cada velocidad
%   tabla.Gff : nv x 1, prealimentación: delta_ff = Gff(v) * kappa
%   tabla.ess : nv x 4, estado de régimen permanente por unidad de kappa
%               (con prealimentación): e_y = 0 y e_psi = ess(:,3)*kappa
%
% POR QUÉ UNA TABLA: A, B y E dependen de vx (términos en 1/vx). Una K
% calculada a 5 m/s no es óptima a 10 m/s (Tema 2.2, diap. 30: gain
% scheduling con la velocidad como variable de programación). Recalcular la
% Riccati cada 2 ms sería un desperdicio: se tabula y se interpola.
%
% PREALIMENTACIÓN (delta_ff). Con solo realimentación, en una curva de radio
% constante el coche se queda con un error e_y ~= 0: la ley -K*x necesita un
% error para "producir" el volante que pide la curva. Se añade un volante
% delta_ff proporcional a kappa y se elige para que, en régimen permanente
% del modelo (x_{k+1} = x_k), el error lateral sea CERO:
%     x = Ad x + Bd(-K x + delta_ff) + Ed (vx kappa)
%     e_y = 0
%   -> sistema lineal de 5 ecuaciones con incógnitas [x; delta_ff].
% Da lo mismo que la fórmula analítica (Rajamani 2012, cap. 3), comprobado
% numéricamente hasta el 4º decimal:
%     delta_ff = L*kappa + Kv*ay + k3*e_psi_ss
%     Kv        = m*lt/(Cad*L) - m*ld/(Cat*L)        (gradiente de subviraje)
%     e_psi_ss  = (-lt + ld*m*vx^2/(Cat*L)) * kappa
% Lectura física: el volante total en régimen debe ser L*kappa + Kv*ay
% (Ackermann + subviraje, Tema 2.2). Como e_psi en régimen NO es cero (el
% coche va con ángulo de deriva), la realimentación ya aporta -k3*e_psi_ss y
% delta_ff pone solo lo que falta. Por eso Gff puede salir NEGATIVA a baja
% velocidad: la realimentación de e_psi ya "se pasa" de volante.

    [Q, R, v] = pesosLQR(p);
    Ts = p.dt;
    nv = numel(v);
    tabla.v = v(:);  tabla.K = zeros(nv,4);  tabla.Gff = zeros(nv,1);
    tabla.ess = zeros(nv,4);

    for j = 1:nv
        [Ad, Bd, Ed] = modeloErrores(v(j), p, Ts);
        K = calcularLQR(Ad, Bd, Q, R);
        tabla.K(j,:) = K;

        % Régimen permanente con kappa = 1 (todo es lineal en kappa)
        w = v(j)*1;                                  % dpsi_ref = vx*kappa
        M = [Ad - Bd*K - eye(4), Bd;                 % x = Ad x + Bd(-Kx+dff) + Ed w
             1 0 0 0,            0 ];                % e_y = 0
        sol = M \ [-Ed*w; 0];
        tabla.ess(j,:) = sol(1:4).';
        tabla.Gff(j)   = sol(5);
    end
    tabla.Q = Q;  tabla.R = R;
end

function [Q, R, v] = pesosLQR(p)
% Pesos por la regla de Bryson (Murray §2.5; Franklin §9.6.1):
%   q_i = 1/(valor máximo aceptable de x_i)^2 ,  R = 1/(delta_max)^2
% Se pueden cambiar desde fuera con p.lqr.Q, p.lqr.R y p.lqr.v_tabla.
    if isfield(p,'lqr') && isfield(p.lqr,'Q'), Q = p.lqr.Q;
    else
        ey_max   = 0.10;   % [m]     error lateral aceptable
        dey_max  = 1.0;    % [m/s]
        eps_max  = 0.10;   % [rad]   ~6 grados
        deps_max = 1.0;    % [rad/s]
        Q = diag([1/ey_max^2, 1/dey_max^2, 1/eps_max^2, 1/deps_max^2]);
    end
    if isfield(p,'lqr') && isfield(p.lqr,'R'), R = p.lqr.R;
    else, R = 1/p.delta_max^2;
    end
    if isfield(p,'lqr') && isfield(p.lqr,'v_tabla'), v = p.lqr.v_tabla;
    else, v = 2:0.5:16;
    end
end
