function [delta, mem] = controlLateralLQR_N2(est, path, p, mem)
% NIVEL 2 = Nivel 1 + prealimentación por curvatura (Rajamani, cap. 3).
%   delta = -K*x + delta_ff
%   delta_ff = L*kappa + Kv*vx^2*kappa + k3*e_psi_ss
% Qué arregla: el desvío en curva (e_y = 0 en régimen permanente del modelo).
    if ~isfield(mem,'K')
        mem.K = gananciaLQR_Euler(p);
    end
    if ~isfield(mem,'pista'), mem.pista = prepararPista(path,5); end
    [x, kappa] = erroresSeguimiento(est, mem.pista);
    vx = max(est.vx, 1);  L = p.ld + p.lt;
    Kv = p.m*p.lt/(p.Cad*L) - p.m*p.ld/(p.Cat*L);            % subviraje
    epsi_ss = (-p.lt + p.ld*p.m*vx^2/(p.Cat*L)) * kappa;       % deriva en régimen
    delta_ff = L*kappa + Kv*vx^2*kappa + mem.K(3)*epsi_ss;
    delta = -mem.K*x + delta_ff;
    delta = max(min(delta, p.delta_max), -p.delta_max);
end
