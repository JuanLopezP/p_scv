function G = av2_gg(fig, pos, mu, g, nombres, colores)
% AV2_GG  Diagrama g-g (aceleración lateral vs longitudinal, en g) con el círculo de adherencia.
%   G = av2_gg(fig, pos, mu, g, nombres, colores)  -> un punto por coche
%   Se actualiza con av2_actGG(G, i, ax_hist, ay_hist) (vectores de los últimos instantes).
%   Círculo = mu (en g): límite del neumático si se usa todo el agarre a la vez (círculo de
%   fricción). En la planta el límite es por eje (Fy saturada a mu*Fz por eje y Fx total
%   limitada aparte), así que el círculo es una referencia, no la restricción exacta.
    T = av2_tema();
    [ax, ar] = av2_panel(fig, pos, 'DIAGRAMA g-g');
    G.ax = ax;
    c = [ar/2 0.45];  R = 0.36;  G.c = c;  G.R = R;  G.esc = R/(1.15*mu);   % 1.15·mu ocupa el radio
    th = linspace(0, 2*pi, 100);
    for f = [0.5 1.0]
        plot(ax, c(1) + f*mu*G.esc*cos(th), c(2) + f*mu*G.esc*sin(th), '-', ...
             'Color', (f == 1)*T.peligro + (f < 1)*[0.35 0.36 0.4], 'LineWidth', 1 + (f==1));
    end
    plot(ax, c(1) + [-R R], c(2)*[1 1], '-', 'Color', [0.35 0.36 0.4]);
    plot(ax, c(1)*[1 1], c(2) + [-R R], '-', 'Color', [0.35 0.36 0.4]);
    av2_texto(ax, c(1) + mu*G.esc*0.72, c(2) + mu*G.esc*0.86, sprintf('\\mu = %.2f', mu), 0.065, T.peligro);
    av2_texto(ax, c(1) + R, c(2) - 0.05, 'a_y', 0.065, T.textoSec, 'HorizontalAlignment', 'right', 'VerticalAlignment', 'top');
    av2_texto(ax, c(1) + 0.02, c(2) + R, 'a_x', 0.065, T.textoSec, 'VerticalAlignment', 'top');
    G.g = g;
    for i = 1:numel(nombres)
        G.estela(i) = plot(ax, NaN, NaN, '-', 'Color', colores(i,:), 'LineWidth', 1.2);
        G.punto(i)  = plot(ax, NaN, NaN, 'o', 'MarkerSize', 9, 'MarkerFaceColor', colores(i,:), ...
                           'MarkerEdgeColor', [1 1 1], 'LineWidth', 1.5);
    end
    G.txt = av2_texto(ax, ar - 0.05, 0.08, '', 0.07, T.texto, 'HorizontalAlignment', 'right');
    G.mu = mu;
end
