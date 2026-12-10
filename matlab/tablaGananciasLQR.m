function tabla = tablaGananciasLQR(p)
% TABLAGANANCIASLQR  Tabla de K y de la prealimentación para varias velocidades.
%   tabla = tablaGananciasLQR(p)   ->  tabla.v, tabla.K, tabla.Gff, tabla.ess
% A, B y E dependen de vx, así que una K de 5 m/s no vale a 10 m/s (gain
% scheduling, Tema 2.2, diap. 30). Calculo la tabla una vez y luego interpolo.
% Prealimentación: solo con realimentación el coche se queda con error en curva.
% Añado delta_ff = Gff(v)*kappa y elijo Gff para que en régimen e_y = 0.
% Da lo mismo que la fórmula de Rajamani (Ackermann + subviraje). Gff puede salir
% negativa a baja velocidad porque la realimentación de e_psi ya pone volante.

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
% Pesos de Bryson: q_i = 1/(máximo aceptable de x_i)^2 y R = 1/delta_max^2.
% Se cambian con p.lqr.Q, p.lqr.R y p.lqr.v_tabla.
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
