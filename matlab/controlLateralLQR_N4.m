function [delta, mem] = controlLateralLQR_N4(est, path, p, mem)
% NIVEL 4 = Nivel 3 + gain scheduling K(vx) y discretización exacta (ZOH).
% Es el LQR final (controlLateralLQR). En E3 casi no cambia nada porque vx
% es casi constante (K varía menos de un 5 %).
    [delta, mem] = controlLateralLQR(est, path, p, mem);
end
