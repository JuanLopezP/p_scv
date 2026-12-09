function E = av2_estela(ax, X, Y, val, rango, tipo, ancho, z)
% AV2_ESTELA  Estela pintada en el suelo (cinta de 'ancho' m) a lo largo de la trayectoria.
%   E = av2_estela(ax, X, Y, val, [vmin vmax], 'error'|'velocidad', ancho, z)
%   E = av2_estela(ax, X, Y, [], [], [r g b], ancho, z)   -> color sólido
%   Se precalcula entera (una cinta cada ~0.25 m) y en cada fotograma solo se muestran las
%   caras ya recorridas: av2_actEstela(E, k).
    if nargin < 7 || isempty(ancho), ancho = 0.35; end
    if nargin < 8 || isempty(z), z = 0.008; end
    X = X(:);  Y = Y(:);
    s = [0; cumsum(hypot(diff(X), diff(Y)))];
    sel = 1;  ult = 0;
    for i = 2:numel(s)
        if s(i) - ult >= 0.25, sel(end+1) = i; ult = s(i); end %#ok<AGROW>
    end
    if sel(end) ~= numel(s), sel(end+1) = numel(s); end
    xs = X(sel);  ys = Y(sel);
    dx = gradient(xs);  dy = gradient(ys);  L = max(hypot(dx, dy), eps);
    nx = -dy./L*ancho/2;  ny = dx./L*ancho/2;
    n = numel(sel);
    V = [xs+nx ys+ny z*ones(n,1); xs-nx ys-ny z*ones(n,1)];
    q = (1:n-1)';
    E.F = [q q+1 n+q+1 n+q];
    if ischar(tipo)
        vm = val(sel);  vm = (vm(1:end-1) + vm(2:end))/2;
        E.C = av2_mapaColor(vm, rango(1), rango(2), tipo);
    else
        E.C = repmat(tipo, n-1, 1);
    end
    % nº de caras visibles para cada muestra original k
    E.nCaras = max(0, interp1(sel, 0:n-1, (1:numel(X))', 'previous', n-1));
    E.h = patch('Parent', ax, 'Vertices', V, 'Faces', E.F(1,:), 'FaceVertexCData', E.C(1,:), ...
                'FaceColor', 'flat', 'EdgeColor', 'none', 'FaceLighting', 'none', 'Visible', 'off', ...
                'HandleVisibility', 'off');
end
