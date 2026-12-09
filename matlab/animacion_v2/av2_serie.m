function S = av2_serie(fig, pos, titulo, etiquetaY, t, Y, colores, refs, xlab)
% AV2_SERIE  Gráfica temporal "en vivo": la curva completa en tenue y la parte ya recorrida en
%   color, con un cursor vertical. Se actualiza con av2_actSerie(S, k).
%   t       vector común de abscisas (tiempo o distancia) o cell con uno por serie
%   Y       cell con las series {y1, y2, ...}
%   colores n x 3
%   refs    struct array con campos y, color, txt, estilo (líneas horizontales de referencia)
    if nargin < 8, refs = []; end
    if nargin < 9, xlab = 't [s]'; end
    T = av2_tema();
    av2_panel(fig, pos, titulo);
    fp = get(fig, 'Position');  px = fp(4)/720;                 % escala de letra con la resolución
    hP = pos(4)*fp(4);                                         % alto del panel en píxeles
    m0 = 42*px/hP;  m1 = 34*px/hP;                             % márgenes inferior/superior fijos
    pin = [pos(1) + 0.15*pos(3), pos(2) + m0*pos(4), 0.80*pos(3), (1 - m0 - m1)*pos(4)];
    ax = axes('Parent', fig, 'Position', pin, 'Color', 'none', 'XColor', T.textoSec, ...
              'YColor', T.textoSec, 'Box', 'off', 'FontUnits', 'pixels', 'FontSize', 11*px, ...
              'TickDir', 'out', 'XGrid', 'on', 'YGrid', 'on', 'GridColor', [1 1 1], 'GridAlpha', 0.12);
    hold(ax, 'on');
    if ~iscell(t), t = repmat({t}, 1, numel(Y)); end
    todos = [];
    for i = 1:numel(Y)
        plot(ax, t{i}, Y{i}, '-', 'Color', 0.45*colores(i,:) + 0.25, 'LineWidth', 0.8);
        todos = [todos; Y{i}(:)]; %#ok<AGROW>
    end
    xr = [min(cellfun(@min, t)) max(cellfun(@max, t))];
    for j = 1:numel(refs)
        plot(ax, xr, refs(j).y*[1 1], refs(j).estilo, 'Color', refs(j).color, 'LineWidth', 1);
        text(xr(2), refs(j).y, [refs(j).txt ' '], 'Parent', ax, 'Color', refs(j).color, ...
             'HorizontalAlignment', 'right', 'VerticalAlignment', 'bottom', 'FontUnits', 'pixels', 'FontSize', 10*px);
        todos = [todos; refs(j).y]; %#ok<AGROW>
    end
    todos = todos(isfinite(todos));
    yl = [min(todos) max(todos)];  m = 0.1*max(diff(yl), eps);
    set(ax, 'XLim', xr, 'YLim', yl + [-m m]);
    xlabel(ax, xlab, 'Color', T.textoSec);  ylabel(ax, etiquetaY, 'Color', T.textoSec);
    for i = 1:numel(Y)
        S.vivo(i) = plot(ax, NaN, NaN, '-', 'Color', colores(i,:), 'LineWidth', 2);
        S.punto(i) = plot(ax, NaN, NaN, 'o', 'MarkerSize', 5, 'MarkerFaceColor', colores(i,:), 'MarkerEdgeColor', 'none');
    end
    S.cursor = plot(ax, [NaN NaN], get(ax, 'YLim'), '-', 'Color', [1 1 1 ]*0.8, 'LineWidth', 0.8);
    S.ax = ax;  S.t = t;  S.Y = Y;
end
