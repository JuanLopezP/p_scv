function [x, kappa, psi_ref] = erroresSeguimiento(est, pista)
% ERRORESSEGUIMIENTO  Errores del coche respecto a la pista (estado del LQR y MPC).
%   [x, kappa, psi_ref] = erroresSeguimiento(est, pista)
%   x = [e_y; de_y; e_psi; de_psi]   (e_y > 0 si el coche está a la izquierda)
% Cómo lo calculo:
%   1) Proyecto el CG sobre el tramo de pista más cercano.
%   2) e_y es la distancia perpendicular a ese tramo, con signo.
%   3) psi_ref y kappa los interpolo dentro del tramo, así no dan saltos.
%   4) de_y = vy + vx*e_psi  y  de_psi = r - vx*kappa (salen del estado, sin derivar).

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
% Proyecto (X,Y) sobre el tramo A->B.
% t: dónde cae (0 en A, 1 en B). e: distancia con signo (>0 a la izquierda). dist: distancia al tramo.
    u  = B - A;  L2 = u*u.';
    w  = [X Y] - A;
    t  = (w*u.') / L2;
    e  = (u(1)*w(2) - u(2)*w(1)) / sqrt(L2);   % producto vectorial 2D
    tc = min(max(t,0),1);
    dist = hypot(X - (A(1)+tc*u(1)), Y - (A(2)+tc*u(2)));
end
