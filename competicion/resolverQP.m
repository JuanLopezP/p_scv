function [z, info] = resolverQP(H, f, Ain, bin, solver)
% RESOLVERQP  Resuelve  min 0.5 z'Hz + f'z  s.a. Ain z <= bin  con lo que haya
% instalado. Aísla la dependencia de toolboxes en UN solo archivo.
%
%   solver = 'auto' (por defecto) | 'sin_restricciones'
%
%   'auto':  1) quadprog  (MATLAB + Optimization Toolbox)
%            2) qp        (Octave, incluido de serie)
%            3) si no hay ninguno: solución sin restricciones -H\f (el
%               controlador después satura delta). Se avisa UNA vez.
%   Si el solver falla (infactible, etc.) también se cae a -H\f.
%
%   info.metodo : 'quadprog' | 'qp' | 'sin_restricciones' | 'respaldo'
%   info.ok     : true si el QP se resolvió con sus restricciones
%
% RIESGO DE INTEGRACIÓN: quadprog es de la Optimization Toolbox. Si el
% ordenador del profesor no la tiene, el MPC sigue funcionando pero SIN
% restricciones (equivale a un LQR con previsión + saturación).

    persistent avisado
    if nargin < 5 || isempty(solver), solver = 'auto'; end
    info.ok = false;  info.metodo = 'sin_restricciones';

    if strcmp(solver, 'sin_restricciones') || isempty(Ain)
        z = -H\f;  info.ok = true;  return
    end

    if exist('quadprog', 'file') == 2
        opts = optimoptions('quadprog', 'Display', 'off');
        [z, ~, flag] = quadprog(H, f, Ain, bin, [], [], [], [], [], opts);
        info.metodo = 'quadprog';  info.ok = (flag > 0);
    elseif exist('qp') > 0
        [z, ~, out] = qp([], H, f, [], [], [], [], [], Ain, bin);
        info.metodo = 'qp';  info.ok = (out.info == 0);
    else
        if isempty(avisado)
            warning('resolverQP: no hay quadprog ni qp; MPC sin restricciones + saturación');
            avisado = true;
        end
        z = -H\f;  info.metodo = 'sin_restricciones';  return
    end

    if ~info.ok || any(~isfinite(z))
        z = -H\f;  info.metodo = 'respaldo';
    end
end