function D = av2_hudConduccion(fig, pos, vmax_kmh, delta_max)
% AV2_HUDCONDUCCION  Panel de conducción: velocímetro, barras de motor/freno y volante.
%   D = av2_hudConduccion(fig, pos, vmax_kmh, delta_max)
%   Se actualiza con av2_actConduccion(D, v_kmh, acel01, freno01, delta).
%   El volante gira lo mismo que las RUEDAS (delta): la planta no tiene relación de dirección.
%   La barra bajo el volante es |delta|/delta_max; se pone roja al llegar al tope (saturación).
    T = av2_tema();
    [ax, ar] = av2_panel(fig, pos);
    D.ax = ax;  D.vmax = vmax_kmh;  D.dmax = delta_max;
    % --- velocímetro
    D.c = [0.50 0.47];  D.R = 0.36;  D.a0 = 225;  D.a1 = -45;
    D.fondo = arco(ax, D.c, D.R, 0.06, D.a0, D.a1, [0.25 0.26 0.29]);
    D.prog  = arco(ax, D.c, D.R, 0.06, D.a0, D.a0-0.01, T.acento);
    paso = pasoBonito(vmax_kmh);
    for v = 0:paso:vmax_kmh
        a = (D.a0 + (D.a1-D.a0)*v/vmax_kmh)*pi/180;
        plot(ax, D.c(1) + [0.27 0.31]*cos(a), D.c(2) + [0.27 0.31]*sin(a), '-', 'Color', T.textoSec, 'LineWidth', 1);
        av2_texto(ax, D.c(1) + 0.22*cos(a), D.c(2) + 0.22*sin(a), sprintf('%d', v), 0.06, T.textoSec, ...
                  'HorizontalAlignment', 'center', 'VerticalAlignment', 'middle');
    end
    D.aguja = plot(ax, [0 0], [0 0], '-', 'Color', T.peligro, 'LineWidth', 2.5);
    D.vtxt = av2_texto(ax, D.c(1), D.c(2)-0.02, '0', 0.20, T.texto, 'FontWeight', 'bold', ...
                       'HorizontalAlignment', 'center', 'VerticalAlignment', 'middle');
    av2_texto(ax, D.c(1), D.c(2)-0.19, 'km/h', 0.07, T.textoSec, 'HorizontalAlignment', 'center');
    % --- barras motor / freno
    xb = [0.96 1.14];  y0 = 0.16;  hb = 0.66;  wb = 0.09;
    for i = 1:2
        patch('Parent', ax, 'XData', xb(i)+[0 wb wb 0], 'YData', y0+[0 0 hb hb], 'FaceColor', [0.22 0.23 0.26], 'EdgeColor', 'none');
    end
    D.bAcel  = patch('Parent', ax, 'XData', xb(1)+[0 wb wb 0], 'YData', y0+[0 0 0 0], 'FaceColor', T.ok, 'EdgeColor', 'none');
    D.bFreno = patch('Parent', ax, 'XData', xb(2)+[0 wb wb 0], 'YData', y0+[0 0 0 0], 'FaceColor', T.peligro, 'EdgeColor', 'none');
    D.y0 = y0;  D.hb = hb;
    av2_texto(ax, xb(1)+wb/2, 0.08, 'ACEL', 0.055, T.textoSec, 'HorizontalAlignment', 'center');
    av2_texto(ax, xb(2)+wb/2, 0.08, 'FRENO', 0.055, T.textoSec, 'HorizontalAlignment', 'center');
    % --- volante (dibujo FS: aro con dos asas y pantalla central)
    D.cv = [min(ar-0.42, 1.62) 0.55];  D.Rv = 0.27;
    D.volBase = volanteGeom();
    for i = 1:numel(D.volBase)
        D.vol(i) = plot(ax, NaN, NaN, '-', 'Color', T.texto, 'LineWidth', 3);
    end
    D.marca = plot(ax, NaN, NaN, '-', 'Color', T.amarillo, 'LineWidth', 4);
    D.dtxt = av2_texto(ax, D.cv(1), 0.13, '\delta = 0.0°', 0.075, T.texto, 'HorizontalAlignment', 'center');
    % barra de saturación
    D.bx = D.cv(1) + [-0.30 0.30];  D.by = 0.035;
    patch('Parent', ax, 'XData', D.bx([1 2 2 1]), 'YData', D.by+[0 0 0.035 0.035], 'FaceColor', [0.22 0.23 0.26], 'EdgeColor', 'none');
    D.bSat = patch('Parent', ax, 'XData', D.cv(1)*[1 1 1 1], 'YData', D.by+[0 0 0.035 0.035], 'FaceColor', T.acento, 'EdgeColor', 'none');
    plot(ax, D.cv(1)*[1 1], D.by+[-0.01 0.045], '-', 'Color', T.textoSec);
end

function h = arco(ax, c, R, w, a0, a1, col)
    a = linspace(a0, a1, 60)*pi/180;
    x = [c(1)+(R+w/2)*cos(a), fliplr(c(1)+(R-w/2)*cos(a))];
    y = [c(2)+(R+w/2)*sin(a), fliplr(c(2)+(R-w/2)*sin(a))];
    h = patch('Parent', ax, 'XData', x, 'YData', y, 'FaceColor', col, 'EdgeColor', 'none');
end

function p = pasoBonito(vmax)
    cand = [5 10 20 25 50];
    p = cand(find(vmax./cand <= 6, 1));
    if isempty(p), p = 50; end
end

function G = volanteGeom()
% Piezas del volante en coordenadas unitarias (radio 1).
    a = linspace(-60, 60, 25)*pi/180;
    G{1} = [cos(a); sin(a)];                    % asa derecha
    G{2} = [-cos(a); sin(a)];                   % asa izquierda
    G{3} = [-0.5 0.5 0.5 -0.5 -0.5; 0.55 0.55 -0.35 -0.35 0.55];   % pantalla/cuerpo central
    G{4} = [-0.87 -0.5 NaN 0.5 0.87; 0.5 0.45 NaN 0.45 0.5];        % unión asas-cuerpo arriba
    G{5} = [-0.87 -0.5 NaN 0.5 0.87; -0.5 -0.30 NaN -0.30 -0.5];    % unión abajo
end
