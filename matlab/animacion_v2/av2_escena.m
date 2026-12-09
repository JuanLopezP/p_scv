function [fig, ax] = av2_escena(nombre, resolucion, op)
% AV2_ESCENA  Figura de tamaño fijo con cielo degradado de fondo y ejes 3D transparentes encima.
%   [fig, ax] = av2_escena('E3 · Autocross', [1280 720])
%   El tamaño fijo hace que el vídeo y la ventana se vean igual. Si tu pantalla es pequeña o
%   tiene escalado de Windows alto, baja 'resolucion' (p. ej. [1024 576]).
    if nargin < 3, op = struct(); end
    T = av2_tema();
    visible = 'on';
    if isfield(op, 'oculta') && op.oculta, visible = 'off'; end
    fig = figure('Color', T.panel, 'Name', nombre, 'NumberTitle', 'off', 'MenuBar', 'none', ...
                 'ToolBar', 'none', 'Units', 'pixels', 'Visible', visible, ...
                 'Position', [40 40 resolucion(1) resolucion(2)], 'Resize', 'off');
    if exist('OCTAVE_VERSION', 'builtin') == 0
        set(fig, 'WindowStyle', 'normal', 'GraphicsSmoothing', 'on');
    end
    % Cielo: patch con degradado vertical en unos ejes 2D al fondo
    axc = axes('Parent', fig, 'Position', [0 0 1 1], 'Visible', 'off', 'XLim', [0 1], 'YLim', [0 1], 'Tag', 'av2_cielo');
    patch('Parent', axc, 'XData', [0 1 1 0], 'YData', [0 0 1 1], ...
          'FaceVertexCData', [T.cielo2; T.cielo2; T.cielo1; T.cielo1], 'FaceColor', 'interp', ...
          'EdgeColor', 'none');
    % Escena 3D
    ax = axes('Parent', fig, 'Position', [0 0 1 1], 'Visible', 'off', 'Color', 'none', 'Tag', 'av2_escena');
    hold(ax, 'on');
    set(ax, 'DataAspectRatio', [1 1 1], 'Projection', 'perspective', 'Clipping', 'off');
    light('Parent', ax, 'Position', [-0.4 -0.6 1], 'Style', 'infinite', 'Color', [1 1 1]);
    light('Parent', ax, 'Position', [0.5 0.7 0.6], 'Style', 'infinite', 'Color', 0.35*[1 1 1]);
end
