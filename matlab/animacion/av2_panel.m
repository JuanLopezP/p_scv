function [ax, ar] = av2_panel(fig, pos, titulo)
% AV2_PANEL  Recuadro oscuro semitransparente (estilo retransmisión) en la posición pos
%   (normalizada [x y ancho alto]). Devuelve ejes 2D con escala 1:1, alto 1 y ancho ar
%   (límites [0 ar] x [0 1]), para que los círculos salgan redondos.
    if nargin < 3, titulo = ''; end
    T = av2_tema();
    fp = get(fig, 'Position');
    ar = (pos(3)*fp(3)) / (pos(4)*fp(4));
    ax = axes('Parent', fig, 'Position', pos, 'Visible', 'off', 'XLim', [0 ar], 'YLim', [0 1], ...
              'Color', 'none', 'DataAspectRatio', [1 1 1]);
    hold(ax, 'on');
    patch('Parent', ax, 'XData', [0 ar ar 0], 'YData', [0 0 1 1], 'FaceColor', T.panel, ...
          'FaceAlpha', T.panelAlfa, 'EdgeColor', 'none');
    patch('Parent', ax, 'XData', [0 0.025 0.025 0], 'YData', [0 0 1 1], 'FaceColor', T.acento, ...
          'EdgeColor', 'none');                                    % filete de color a la izquierda
    if ~isempty(titulo)
        text(0.07, 0.95, titulo, 'Parent', ax, 'Color', T.textoSec, 'FontWeight', 'bold', ...
             'FontUnits', 'pixels', 'FontSize', 13*fp(4)/720, 'VerticalAlignment', 'top', 'Interpreter', 'tex');
    end
end
