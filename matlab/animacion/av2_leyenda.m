function av2_leyenda(fig, items, pos)
% AV2_LEYENDA  Panel "QUÉ ES CADA COSA" para que los vídeos se entiendan sin explicación.
%   av2_leyenda(fig, items)        items = {color, 'texto', tipo; ...}
%   tipo: 'coche' (cuadro relleno), 'fantasma' (cuadro translúcido), 'linea', 'discont',
%         'punto', 'error' (degradado verde-rojo) o 'velocidad' (degradado azul-rojo)
%   pos (opcional): [x y ancho] normalizados; el alto se calcula con el nº de filas.
    if isempty(items), return; end
    fp = get(fig, 'Position');
    n = size(items, 1);
    fila = 26/720;
    if nargin < 3 || isempty(pos), pos = [0.012 0.285 0.255]; end
    alto = 0.045 + n*fila + 0.012;
    [ax, ar] = av2_panel(fig, [pos(1) pos(2) pos(3) alto], 'LEYENDA');
    T = av2_tema();
    hf = 1/alto*fila;                          % alto de fila en unidades del panel (0..1)
    px = fp(4)/720;
    for i = 1:n
        c = items{i,1};  txt = items{i,2};  tipo = items{i,3};
        y = 1 - (0.045/alto) - (i - 0.5)*hf - 0.01;
        x0 = 0.07;  w = 0.14;  h = 0.42*hf;
        switch tipo
            case 'coche'
                patch('Parent', ax, 'XData', x0 + [0 w w 0], 'YData', y + [-h -h h h]/2, 'FaceColor', c, 'EdgeColor', [1 1 1]*0.9);
            case 'fantasma'
                patch('Parent', ax, 'XData', x0 + [0 w w 0], 'YData', y + [-h -h h h]/2, 'FaceColor', c, 'FaceAlpha', 0.45, 'EdgeColor', c);
            case 'linea'
                plot(ax, x0 + [0 w], [y y], '-', 'Color', c, 'LineWidth', 4);
            case 'discont'
                plot(ax, x0 + [0 w], [y y], '--', 'Color', c, 'LineWidth', 2);
            case 'punto'
                plot(ax, x0 + w/2, y, 'o', 'MarkerSize', 7, 'MarkerFaceColor', c, 'MarkerEdgeColor', [1 1 1]*0.9);
            case {'error', 'velocidad'}
                cs = av2_mapaColor(linspace(0, 1, 4)', 0, 1, tipo);
                xs = x0 + w*linspace(0, 1, 4);
                patch('Parent', ax, 'XData', [xs fliplr(xs)], 'YData', [y-h/2*ones(1,4) y+h/2*ones(1,4)], ...
                      'FaceVertexCData', [cs; flipud(cs)], 'FaceColor', 'interp', 'EdgeColor', 'none');
        end
        text(x0 + w + 0.05, y, txt, 'Parent', ax, 'Color', T.texto, 'FontUnits', 'pixels', ...
             'FontSize', 13*px, 'VerticalAlignment', 'middle', 'Interpreter', 'tex');
    end
end
