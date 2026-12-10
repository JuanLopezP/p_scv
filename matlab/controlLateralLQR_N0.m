function [delta, mem] = controlLateralLQR_N0(est, path, p, mem)
% NIVEL 0. LQR mínimo.
% - Modelo en errores a vx = v_set, discretizado con Euler. K fija con dlqr.
% - Errores con errorLateral (rumbo del segmento más cercano) y de_psi = r.
% - Sin prealimentación.
% Problema que deja: el rumbo de referencia va a saltos y el volante hace un
% "peine" (~165 rad/s). Además se desvía en las curvas.
    if ~isfield(mem,'K')
        mem.K = gananciaLQR_Euler(p);
    end
    [e_y, tang] = errorLateral(est.X, est.Y, path);
    e_psi = atan2(sin(est.psi - tang), cos(est.psi - tang));
    x = [e_y; est.vy + est.vx*e_psi; e_psi; est.r];
    delta = -mem.K*x;
    delta = max(min(delta, p.delta_max), -p.delta_max);
end
