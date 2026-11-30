function [delta, mem] = controlLateralLQR_N4(est, path, p, mem)
% NIVEL 4 = Nivel 3 + gain scheduling K(v_x) y discretización exacta (ZOH).
% Es controlLateralLQR (la versión completa): tabla de K y de la
% prealimentación para v = 2..16 m/s, interpolada con la v_x actual.
% Tema 2.2, diap. 30. En E3 casi no cambia nada (v_x ~ cte, K varía < 5 %).
    [delta, mem] = controlLateralLQR(est, path, p, mem);
end
