function [v_ref, s0] = velocidadPerfil(perfil, X, Y, vx, t_ant)
% VELOCIDADPERFIL  Consigna de velocidad para el coche en la posición (X, Y).
%
%   [v_ref, s0] = velocidadPerfil(perfil, X, Y, vx, t_ant)
%
%   perfil : salida de perfilVelocidad
%   X, Y   : posición del coche (real en E3, ESTIMADA por el EKF en E5)
%   vx     : velocidad actual [m/s]
%   t_ant  : anticipación [s] (por defecto 0,4 s)
%
%   v_ref  : velocidad objetivo [m/s]
%   s0     : distancia recorrida en la vuelta donde está el coche [m]
%
% CÓMO FUNCIONA
%   1) Busco el punto de la pista más cercano al coche -> s0.
%   2) Miro el tramo que voy a recorrer en los próximos t_ant segundos
%      (de s0 a s0 + vx*t_ant) y me quedo con la velocidad MÁS BAJA del perfil.
%   Por qué el paso 2: el PI tarda en frenar. Si le pido la velocidad de la
%   curva justo al llegar, ya es tarde. Mirando un poco por delante empieza a
%   frenar antes. Con estado estimado (E5) también cubre el error del GPS.

    if nargin < 5, t_ant = 0.4; end
    P = perfil.P;  N = size(P,1);

    % 1) Punto más cercano y proyección sobre el tramo i -> i+1
    [~, i] = min((P(:,1)-X).^2 + (P(:,2)-Y).^2);
    j  = mod(i, N) + 1;
    u  = P(j,:) - P(i,:);
    t  = ((X-P(i,1))*u(1) + (Y-P(i,2))*u(2)) / (u*u.');
    t  = min(max(t, -1), 1);                 % puede caer en el tramo anterior
    s0 = mod(perfil.s(i) + t*hypot(u(1),u(2)), perfil.L);

    % 2) Mínimo del perfil en la ventana [s0, s0 + vx*t_ant]
    s_ven = mod(s0 + linspace(0, max(vx,0)*t_ant, 6)', perfil.L);
    v_ven = interp1([perfil.s; perfil.L], [perfil.v; perfil.v(1)], s_ven, 'linear');
    v_ref = min(v_ven);
end
