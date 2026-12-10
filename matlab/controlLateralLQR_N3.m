function [delta, mem] = controlLateralLQR_N3(est, path, p, mem)
% NIVEL 3 = Nivel 2, pero K sale de resolver Riccati a mano (calcularLQR).
% El resultado es el mismo que con dlqr. Sirve para ver de dónde sale K
% y quita la dependencia de la toolbox.
    if ~isfield(mem,'K')
        [Ad, Bd, Q, R] = modeloEuler(p);
        mem.K = calcularLQR(Ad, Bd, Q, R);
    end
    if ~isfield(mem,'pista'), mem.pista = prepararPista(path,5); end
    [x, kappa] = erroresSeguimiento(est, mem.pista);
    vx = max(est.vx, 1);  L = p.ld + p.lt;
    Kv = p.m*p.lt/(p.Cad*L) - p.m*p.ld/(p.Cat*L);
    epsi_ss = (-p.lt + p.ld*p.m*vx^2/(p.Cat*L)) * kappa;
    delta_ff = L*kappa + Kv*vx^2*kappa + mem.K(3)*epsi_ss;
    delta = -mem.K*x + delta_ff;
    delta = max(min(delta, p.delta_max), -p.delta_max);
end
