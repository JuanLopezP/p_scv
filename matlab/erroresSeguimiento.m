function [x, kappa, psi_ref] = erroresSeguimiento(est, pista)
% ERRORESSEGUIMIENTO  Calcula el estado del LQR a partir del estado del coche.
%
%   [x, kappa, psi_ref] = erroresSeguimiento(est, pista)
%
%   est   : struct con X, Y, psi, vx, vy, r (lo que simularE3 pasa al control)
%   pista : salida de prepararPista
%
%   x       = [e_y; de_y; e_psi; de_psi]   (mismo orden que modeloErrores)
%   kappa   : curvatura de la pista en el punto más cercano [1/m]
%   psi_ref : rumbo de la pista en ese punto [rad]
%
% CÓMO SE OBTIENE CADA ERROR (todo medido en el CG, como el modelo):
%   1) Se proyecta el CG sobre la poligonal: vértice más cercano i y, de los
%      dos segmentos que tocan i, el que contiene la proyección. t in [0,1]
%      dice en qué punto del segmento a->b cae.
%   2) e_y   = componente del vector (CG - punto a) perpendicular al segmento,
%              con signo: >0 a la IZQUIERDA (igual que errorLateral).
%   3) psi_ref y kappa se INTERPOLAN entre a y b con t. Así psi_ref no da
%      saltos al cambiar de segmento (el problema que viste con Stanley).
%      e_psi = psi - psi_ref, envuelto a [-pi, pi].
%   4) Derivadas (cinemática del error, apuntes §3.3 paso 2):
%        de_y   = vy + vx*e_psi        (velocidad lateral respecto a la pista)
%        de_psi = r  - vx*kappa        (giro del coche menos giro de la pista)
%      No se derivan numéricamente: salen de vy y r, que están en el estado.

    P = pista.P;  N = size(P,1);
    X = est.X;  Y = est.Y;

    % 1) Vértice más cercano y segmentos vecinos
    d2 = (P(:,1)-X).^2 + (P(:,2)-Y).^2;
    [~, i] = min(d2);
    ip = mod(i, N) + 1;          % siguiente
    im = mod(i-2, N) + 1;        % anterior

    % Proyección sobre el segmento i->ip
    [t1, e1, dist1] = proyectar(P(i,:),  P(ip,:), X, Y);
    % Proyección sobre el segmento im->i
    [t2, e2, dist2] = proyectar(P(im,:), P(i,:),  X, Y);

    if dist1 <= dist2            % me quedo con el segmento más cercano
        a = i;  b = ip;  t = min(max(t1,0),1);  e_y = e1;
    else
        a = im; b = i;   t = min(max(t2,0),1);  e_y = e2;
    end

    % 3) Interpolación de psi_ref y kappa
    dpsi    = atan2(sin(pista.psi(b)-pista.psi(a)), cos(pista.psi(b)-pista.psi(a)));
    psi_ref = pista.psi(a) + t*dpsi;
    kappa   = (1-t)*pista.kappa(a) + t*pista.kappa(b);

    e_psi = est.psi - psi_ref;
    e_psi = atan2(sin(e_psi), cos(e_psi));

    % 4) Derivadas de los errores
    de_y   = est.vy + est.vx*e_psi;
    de_psi = est.r  - est.vx*kappa;

    x = [e_y; de_y; e_psi; de_psi];
end

function [t, e, dist] = proyectar(A, B, X, Y)
% Proyección del punto (X,Y) sobre el segmento A->B.
%   t    : posición a lo largo del segmento (0 en A, 1 en B)
%   e    : distancia perpendicular con signo (>0 a la izquierda de A->B)
%   dist : distancia al punto más cercano del segmento
    u  = B - A;  L2 = u*u.';
    w  = [X Y] - A;
    t  = (w*u.') / L2;
    e  = (u(1)*w(2) - u(2)*w(1)) / sqrt(L2);   % producto vectorial 2D
    tc = min(max(t,0),1);
    dist = hypot(X - (A(1)+tc*u(1)), Y - (A(2)+tc*u(2)));
end
