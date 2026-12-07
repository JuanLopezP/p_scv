function [stop, mem] = frenadoEmergencia(est, obst, p, mem)
% FRENADOEMERGENCIA  AEB por TTC (P5). Implementación de Juan en clase, copiada de
% P5_estimacion_estado_ALUMNO.mlx sin cambios de lógica.
%   [stop, mem] = frenadoEmergencia(est, obst, p, mem)
%   obst.X, obst.Y : obstáculo estático     p.ttc_umbral : umbral de disparo [s]
%   mem.latched    : cerrojo (una vez disparado, sigue frenando)

    % calcular ttc 
    dx = obst.X - est.X;
    dy = obst.Y - est.Y;
    rango = hypot(dx,dy); % distancia al obstáculo

    % ¿está el obstáculo delante? 
    delante = (cos(est.psi)*dx + sin(est.psi)*dy) > 0; 
    
    v_cierre = est.vx; 

    if delante && v_cierre > 0.1 
        ttc = rango/v_cierre;
    else
        ttc = inf; 
    end 

    disparo = delante && (ttc < p.ttc_umbral); % ¿me voy a comer el obstáculo? TRUE | FALSE
    mem.latched = mem.latched || disparo; % una vez activado el AEB, mantenerlo activado
    stop = mem.latched; 
end
