function av2_actSerie(S, k)
% k: índice actual (escalar, o vector con uno por serie si tienen distinta longitud)
    if isscalar(k), k = k*ones(1, numel(S.Y)); end
    for i = 1:numel(S.Y)
        ki = min(k(i), numel(S.Y{i}));
        set(S.vivo(i), 'XData', S.t{i}(1:ki), 'YData', S.Y{i}(1:ki));
        set(S.punto(i), 'XData', S.t{i}(ki), 'YData', S.Y{i}(ki));
    end
    set(S.cursor, 'XData', S.t{1}(min(k(1), numel(S.t{1})))*[1 1]);
end
