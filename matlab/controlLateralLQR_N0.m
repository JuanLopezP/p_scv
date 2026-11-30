function [delta, mem] = controlLateralLQR_N0(est, path, p, mem)
% NIVEL 0 - LQR mínimo.
%   - Modelo de bicicleta en errores (apuntes §3.3) a v_x = v_set, Euler.
%   - K constante con dlqr (Control System Toolbox).
%   - Errores medidos con errorLateral (rumbo del segmento más cercano).
%   - de_psi = r  (supone kappa = 0: pista recta).  Sin prealimentación.
% Fallo que deja: psi_ref escalonado -> delta en "peine" (~165 rad/s) y
% desvío en curva.
    if ~isfield(mem,'K')
        mem.K = gananciaLQR_Euler(p);
    end
    [e_y, tang] = errorLateral(est.X, est.Y, path);
    e_psi = atan2(sin(est.psi - tang), cos(est.psi - tang));
    x = [e_y; est.vy + est.vx*e_psi; e_psi; est.r];
    delta = -mem.K*x;
    delta = max(min(delta, p.delta_max), -p.delta_max);
end
