function av2_actGG(G, i, axh, ayh)
% axh, ayh en m/s^2 (vectores: estela; el último es el instante actual).
    x = G.c(1) + ayh/G.g*G.esc;  y = G.c(2) + axh/G.g*G.esc;
    set(G.estela(i), 'XData', x, 'YData', y);
    set(G.punto(i), 'XData', x(end), 'YData', y(end));
    if i == 1
        uso = hypot(axh(end), ayh(end)) / (G.mu*G.g);
        set(G.txt, 'String', sprintf('%.2f g  (%.0f%% de \\mu)', hypot(axh(end), ayh(end))/G.g, 100*uso));
    end
end
