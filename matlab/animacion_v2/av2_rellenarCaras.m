function F = av2_rellenarCaras(F)
% AV2_RELLENARCARAS  Rellena las caras con menos vértices repitiendo su último vértice en vez
%   de con NaN. Mismo dibujo en MATLAB, y evita un fallo de Octave que une los NaN al origen.
    for i = 1:size(F,1)
        j = find(isnan(F(i,:)), 1);
        if ~isempty(j), F(i,j:end) = F(i,j-1); end
    end
end
