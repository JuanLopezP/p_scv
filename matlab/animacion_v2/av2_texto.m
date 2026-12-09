function h = av2_texto(ax, x, y, s, tam, color, varargin)
% AV2_TEXTO  Texto con tamaño relativo al alto de los ejes (escala con la resolución).
    if nargin < 6 || isempty(color), T = av2_tema(); color = T.texto; end
    h = text(x, y, s, 'Parent', ax, 'Color', color, 'FontUnits', 'normalized', 'FontSize', tam, ...
             'Interpreter', 'tex', varargin{:});
end
