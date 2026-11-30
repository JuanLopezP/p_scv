function [delta, mem] = controlLateralLQR(est, path, p, mem)
% CONTROLLATERALLQR  Control lateral LQR con gain scheduling y prealimentación.
% Misma interfaz que controlLateralPP y controlLateralStanley, así que se
% llama desde el selector controlLateral (p.elegir_modelo = 3).
%
%   [delta, mem] = controlLateralLQR(est, path, p, mem)
%
% Ley de control:
%     delta = -K(vx) * x  +  Gff(vx) * kappa      y después saturación
%             \_________/    \______________/
%             realimentación  prealimentación (volante que pide la curva)
%
% Flujo en cada paso:
%   1) (solo la 1ª vez) prepara la pista (psi_ref, kappa) y la tabla K(v)
%      y lo guarda en mem -> no se recalcula en cada paso.
%   2) calcula x = [e_y, de_y, e_psi, de_psi] y kappa  (erroresSeguimiento)
%   3) interpola K y Gff para la vx actual          (gain scheduling)
%   4) delta = -K*x + Gff*kappa ; satura a +-delta_max
%
% Parámetros opcionales (si no existen se usan valores por defecto, para no
% romper la integración):
%   p.lqr.Q, p.lqr.R, p.lqr.v_tabla  (ver tablaGananciasLQR)
%   p.lqr.usar_ff   (true por defecto) activa la prealimentación
%   p.lqr.nSuav     (5 por defecto) suavizado de kappa

    % ---- 1) Inicialización (una sola vez; mem sobrevive entre pasos)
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

    % Telemetría (útil para gráficas; no afecta al control)
    mem.lqr.x = x;  mem.lqr.delta_fb = delta_fb;  mem.lqr.delta_ff = delta_ff;
end
