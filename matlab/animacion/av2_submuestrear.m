function idx = av2_submuestrear(P, sep, cerrada)
% AV2_SUBMUESTREAR  Índices de P (n x 2) separados al menos 'sep' metros a lo largo de la curva.
%   Sirve para dibujar los conos con separación realista: los puntos de generarPista están a
%   ~0.9 m, mucho más juntos que los conos de una pista FS real. Es solo visual.
    if nargin < 3, cerrada = true; end
    d = [0; cumsum(hypot(diff(P(:,1)), diff(P(:,2))))];
    idx = 1;  ult = 0;
    for i = 2:size(P,1)
        if d(i) - ult >= sep, idx(end+1) = i; ult = d(i); end %#ok<AGROW>
    end
    if cerrada && numel(idx) > 1
        tot = d(end) + hypot(P(end,1)-P(1,1), P(end,2)-P(1,2));
        if tot - d(idx(end)) < 0.6*sep, idx(end) = []; end
    end
end
