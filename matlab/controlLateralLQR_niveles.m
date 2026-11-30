function [delta, mem] = controlLateralLQR_niveles(est, path, p, mem)
% Sub-selector del LQR: elige el nivel con p.lqr.nivel (0..4; por defecto 4 = LQR final).
% En controlLateral.m, el caso 3 llama a esta función.
    nivel = 4;                                   % LQR final por defecto
    if isfield(p,'lqr') && isfield(p.lqr,'nivel'), nivel = p.lqr.nivel; end
    switch nivel
        case 0, [delta, mem] = controlLateralLQR_N0(est, path, p, mem);
        case 1, [delta, mem] = controlLateralLQR_N1(est, path, p, mem);
        case 2, [delta, mem] = controlLateralLQR_N2(est, path, p, mem);
        case 3, [delta, mem] = controlLateralLQR_N3(est, path, p, mem);
        case 4, [delta, mem] = controlLateralLQR_N4(est, path, p, mem);
        otherwise, error('p.lqr.nivel debe ser 0, 1, 2, 3 o 4');
    end
end
