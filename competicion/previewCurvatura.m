function [kap, s0, pista] = previewCurvatura(pista, X, Y, vx, Ts, N)
% PREVIEWCURVATURA  (Nivel 1) Curvatura de la pista en los puntos por los que
% PASARÁ el coche a lo largo del horizonte del MPC.
%
%   [kap, s0, pista] = previewCurvatura(pista, X, Y, vx, Ts, N)
%
%   pista : salida de prepararPista (lqr/). Si no tiene los campos s y L,
%           se añaden aquí y se devuelven para guardarlos en mem.
%   X, Y  : posición del CG
%   vx    : velocidad longitudinal actual [m/s]
%   Ts, N : periodo y nº de pasos del horizonte del MPC
%
%   kap : (N+1) x 1, kappa_0 ... kappa_N  [1/m]  (kappa_0 = donde estoy ahora)
%   s0  : abscisa curvilínea actual del CG sobre la línea central [m]
%
% HIPÓTESIS (la misma que el modelo interno): vx constante durante el
% horizonte. Entonces el paso i del horizonte cae en
%       s_i = s0 + i * vx * Ts ,   i = 0..N
% y kappa_i se interpola en kappa(s) de la pista.
%
% PISTA CERRADA: s_i puede pasar de la longitud de la vuelta L. Se usa
% mod(s_i, L) y se repite el primer punto al final de la tabla (s = L) para
% que la interpolación entre el último vértice y el primero sea continua.

    % ---- abscisa s de cada vértice (una vez)
    if ~isfield(pista, 's')
        pista.s = [0; cumsum(pista.ds(1:end-1))];
        pista.L = sum(pista.ds);
    end
    P = pista.P;  Nv = size(P,1);

    % ---- s0: proyección del CG sobre la poligonal (igual que erroresSeguimiento)
    d2 = (P(:,1)-X).^2 + (P(:,2)-Y).^2;
    [~, i] = min(d2);
    ip = mod(i, Nv) + 1;   im = mod(i-2, Nv) + 1;
    [t1, dist1] = proyectarT(P(i,:),  P(ip,:), X, Y);
    [t2, dist2] = proyectarT(P(im,:), P(i,:),  X, Y);
    if dist1 <= dist2, a = i;  t = t1;  else, a = im;  t = t2;  end
    s0 = pista.s(a) + t*pista.ds(a);

    % ---- puntos del horizonte y curvatura interpolada (con vuelta cerrada)
    s_i = s0 + (0:N)' * max(vx, 0) * Ts;
    s_i = mod(s_i, pista.L);
    kap = interp1([pista.s; pista.L], [pista.kappa; pista.kappa(1)], s_i, 'linear');
end

function [t, dist] = proyectarT(A, B, X, Y)
% Fracción t in [0,1] de la proyección de (X,Y) sobre el segmento A->B
    d = B - A;  L2 = d*d.';
    t = ((X-A(1))*d(1) + (Y-A(2))*d(2)) / L2;
    t = min(max(t, 0), 1);
    Q = A + t*d;
    dist = hypot(X-Q(1), Y-Q(2));
end
