function [delta, mem] = controlLateralLQR(est, path, p, mem)
% CONTROLLATERALLQR  LQR final (nivel 4): gain scheduling + prealimentación.
%   [delta, mem] = controlLateralLQR(est, path, p, mem)
% Ley de control:  delta = -K(vx)*x + Gff(vx)*kappa, y después saturo.
% En cada paso:
%   1) Solo la primera vez preparo la pista y la tabla K(v) y las guardo en mem.
%   2) Calculo los errores x = [e_y, de_y, e_psi, de_psi] y kappa.
%   3) Interpolo K y Gff con la vx actual.
%   4) Aplico la ley y saturo a delta_max.
% Ajustes opcionales en p.lqr: Q, R, v_tabla, usar_ff, nSuav.

    % ---- 1) Inicialización (solo la primera vez)
    if ~isfield(mem, 'lqr')
        nSuav = 5;
        if isfield(p,'lqr') && isfield(p.lqr,'nSuav'), nSuav = p.lqr.nSuav; end
        mem.lqr.pista = prepararPista(path, nSuav);
        mem.lqr.tabla = tablaGananciasLQR(p);
    end
    usar_ff = true;
    if isfield(p,'lqr') && isfield(p.lqr,'usar_ff'), usar_ff = p.lqr.usar_ff; end

    % ---- 2) Estado del LQR (errores respecto a la pista)
    [x, kappa] = erroresSeguimiento(est, mem.lqr.pista);

    % ---- 3) Gain scheduling: interpolación lineal en la tabla
    tb = mem.lqr.tabla;
    v  = min(max(est.vx, tb.v(1)), tb.v(end));     % no extrapolar fuera de la tabla
    K   = interp1(tb.v, tb.K,   v);                % 1 x 4
    Gff = interp1(tb.v, tb.Gff, v);

    % ---- 4) Ley de control + saturación a posteriori
    delta_fb = -K*x;
    delta_ff = usar_ff * Gff * kappa;
    delta    = delta_fb + delta_ff;
    delta    = max(min(delta, p.delta_max), -p.delta_max);

    % Telemetría para gráficas (no afecta al control)
    mem.lqr.x = x;  mem.lqr.delta_fb = delta_fb;  mem.lqr.delta_ff = delta_ff;
end
