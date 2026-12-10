function [z, info] = resolverQP(H, f, Ain, bin, solver)
% RESOLVERQP  Resuelve el QP con lo que haya instalado.
%   [z, info] = resolverQP(H, f, Ain, bin, solver)
%   'auto': quadprog (Optimization Toolbox).
%   Si no está instalado o falla, uso la solución sin restricciones -H\f y aviso una vez.
% Riesgo de integración: sin Optimization Toolbox el MPC funciona, pero sin
% restricciones (como un LQR con anticipación y saturación).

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
    else
        if isempty(avisado)
            warning('resolverQP: no hay quadprog; MPC sin restricciones + saturación');
            avisado = true;
        end
        z = -H\f;  info.metodo = 'sin_restricciones';  return
    end

    if ~info.ok || any(~isfinite(z))
        z = -H\f;  info.metodo = 'respaldo';
    end
end