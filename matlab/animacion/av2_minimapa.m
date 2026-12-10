function M = av2_minimapa(fig, pos, centro, colores, titulo)
% AV2_MINIMAPA  Vista cenital de la pista con la posición de cada coche y su estela.
%   Se actualiza con av2_actMinimapa(M, i, X, Y, psi, Xtraza, Ytraza).
    if nargin < 5, titulo = 'Mapa'; end
    T = av2_tema();
    [ax, ar] = av2_panel(fig, pos, titulo);
    M.ax = ax;
    xr = [min(centro(:,1)) max(centro(:,1))];  yr = [min(centro(:,2)) max(centro(:,2))];
    esc = min((ar - 0.12)/diff(xr), 0.74/diff(yr));
    M.f = @(X, Y) deal(ar/2 + (X - mean(xr))*esc, 0.43 + (Y - mean(yr))*esc);
    [x, y] = M.f(centro([1:end 1],1), centro([1:end 1],2));
    plot(ax, x, y, '-', 'Color', [0.45 0.47 0.52], 'LineWidth', 5);
    plot(ax, x, y, '-', 'Color', [0.25 0.26 0.29], 'LineWidth', 3);
    [xs, ys] = M.f(centro(1,1), centro(1,2));
    plot(ax, xs, ys, 's', 'MarkerSize', 6, 'MarkerFaceColor', [1 1 1], 'MarkerEdgeColor', 'none');
    for i = 1:size(colores,1)
        M.traza(i) = plot(ax, NaN, NaN, '-', 'Color', colores(i,:), 'LineWidth', 1.5);
        M.punto(i) = patch('Parent', ax, 'XData', NaN(1,3), 'YData', NaN(1,3), 'FaceColor', colores(i,:), ...
                           'EdgeColor', [1 1 1], 'LineWidth', 1);
    end
    M.esc = esc;
end
