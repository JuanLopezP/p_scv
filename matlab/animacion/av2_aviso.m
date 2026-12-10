function A = av2_aviso(fig)
% AV2_AVISO  Cartel central para eventos (META, ¡FRENA!, AEB, FUERA DE CONOS...).
%   A = av2_aviso(fig);  av2_actAviso(A, 'texto', color)  /  av2_actAviso(A, '')  lo oculta.
    A.ax = axes('Parent', fig, 'Position', [0.31 0.74 0.36 0.075], 'Visible', 'off', ...
                'XLim', [0 1], 'YLim', [0 1], 'Color', 'none');
    hold(A.ax, 'on');
    A.fondo = patch('Parent', A.ax, 'XData', [0 1 1 0], 'YData', [0 0 1 1], 'FaceColor', [0 0 0], ...
                    'FaceAlpha', 0.85, 'EdgeColor', 'none', 'Visible', 'off');
    A.txt = av2_texto(A.ax, 0.5, 0.5, '', 0.55, [1 1 1], 'FontWeight', 'bold', ...
                      'HorizontalAlignment', 'center', 'VerticalAlignment', 'middle');
end
