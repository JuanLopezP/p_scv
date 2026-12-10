function [v_ref, s0] = velocidadPerfil(perfil, X, Y, vx, t_ant)
% VELOCIDADPERFIL  Consigna de velocidad en la posición del coche.
%   [v_ref, s0] = velocidadPerfil(perfil, X, Y, vx, t_ant)
% Se llama en cada paso. Hace dos cosas:
%   1) Busca el punto de la pista más cercano al coche (s0).
%   2) Mira lo que va a recorrer en los próximos t_ant segundos y se queda con
%      la velocidad más baja. O sea, avisa al PI antes de la frenada porque tarda
%      en reaccionar. En E5 también cubre el error del GPS.
% En E5 X e Y son las estimadas, que es lo único que conoce el coche.

    if nargin < 5, t_ant = 0.4; end
    P = perfil.P;  N = size(P,1);

    % 1) Punto más cercano y proyección sobre el tramo siguiente
    [~, i] = min((P(:,1)-X).^2 + (P(:,2)-Y).^2);
    j  = mod(i, N) + 1;
    u  = P(j,:) - P(i,:);
    t  = ((X-P(i,1))*u(1) + (Y-P(i,2))*u(2)) / (u*u.');
    t  = min(max(t, -1), 1);
    s0 = mod(perfil.s(i) + t*hypot(u(1),u(2)), perfil.L);

    % 2) Mínimo del perfil entre s0 y s0 + vx*t_ant
    s_ven = mod(s0 + linspace(0, max(vx,0)*t_ant, 6)', perfil.L);
    v_ven = interp1([perfil.s; perfil.L], [perfil.v; perfil.v(1)], s_ven, 'linear');
    v_ref = min(v_ven);
end
