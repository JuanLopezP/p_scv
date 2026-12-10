function av2_actMinimapa(M, i, X, Y, psi, Xt, Yt)
    [x, y] = M.f(X, Y);
    s = 0.045;                                         % tamaño del triángulo (unidades del panel)
    tri = [1.4 0; -0.8 0.75; -0.8 -0.75]*s;
    c = cos(psi);  sn = sin(psi);
    set(M.punto(i), 'XData', x + c*tri(:,1) - sn*tri(:,2), 'YData', y + sn*tri(:,1) + c*tri(:,2));
    if nargin > 5
        [xt, yt] = M.f(Xt, Yt);
        set(M.traza(i), 'XData', xt, 'YData', yt);
    end
end
