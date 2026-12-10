function H = av2_cabecera(fig, titulo, subtitulo, pos)
% AV2_CABECERA  Rótulo superior izquierdo: nombre de la prueba, subtítulo, cronómetro y una línea
%   de información. Se actualiza con av2_actCabecera(H, t, info).
    if nargin < 4, pos = [0.012 0.85 0.42 0.135]; end
    T = av2_tema();
    [ax, ar] = av2_panel(fig, pos);
    H.ax = ax;
    av2_texto(ax, 0.08, 0.75, titulo, 0.25, T.texto, 'FontWeight', 'bold');
    av2_texto(ax, 0.08, 0.43, subtitulo, 0.17, T.acento);
    H.tiempo = av2_texto(ax, ar-0.08, 0.72, '0.00 s', 0.28, T.texto, 'FontWeight', 'bold', ...
                         'HorizontalAlignment', 'right');
    H.info = av2_texto(ax, 0.08, 0.15, '', 0.15, T.textoSec);
end
