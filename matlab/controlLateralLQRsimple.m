function [delta, mem] = controlLateralLQRsimple(est, path, p, mem)
% (Variante de comparación, 23-11-2026. Necesita dlqr: Control System Toolbox o pkg control de Octave.)
% Version minima: K fija (calculada a v_set), Euler, errores de errorLateral,
% sin curvatura ni prealimentacion.
    if ~isfield(mem,'K')
        vx = p.v_set; m=p.m; Iz=p.Iz; ld=p.ld; lt=p.lt; Cd=p.Cad; Ct=p.Cat;
        A = [0 1 0 0;
             0 -(Cd+Ct)/(m*vx) (Cd+Ct)/m (-Cd*ld+Ct*lt)/(m*vx);
             0 0 0 1;
             0 -(Cd*ld-Ct*lt)/(Iz*vx) (Cd*ld-Ct*lt)/Iz -(Cd*ld^2+Ct*lt^2)/(Iz*vx)];
        B = [0; Cd/m; 0; Cd*ld/Iz];
        Ad = eye(4) + A*p.dt;  Bd = B*p.dt;
        Q = diag([1/0.1^2, 1, 1/0.1^2, 1]);  R = 1/p.delta_max^2;
        mem.K = dlqr(Ad, Bd, Q, R);
    end
    % [e_y, tang] = errorLateral(est.X, est.Y, path);
    % e_psi = atan2(sin(est.psi - tang), cos(est.psi - tang));
    % x = [e_y; est.vy + est.vx*e_psi; e_psi; est.r];
    % NIVEL 1: errores medidos sobre la pista interpolada (sin saltos)
    if ~isfield(mem,'pista'), mem.pista = prepararPista(path,5); end
    [x, kappa] = erroresSeguimiento(est, mem.pista);
    % NIVEL 2: prealimentación por curvatura
    vx = max(est.vx, 1);  L = p.ld + p.lt;
    Kv = p.m*p.lt/(p.Cad*L) - p.m*p.ld/(p.Cat*L);          % subviraje
    epsi_ss = (-p.lt + p.ld*p.m*vx^2/(p.Cat*L)) * kappa;     % deriva en régimen
    delta_ff = L*kappa + Kv*vx^2*kappa + mem.K(3)*epsi_ss;
    delta = -mem.K*x + delta_ff;
    delta = max(min(delta, p.delta_max), -p.delta_max);
end
