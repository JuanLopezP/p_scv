function h = av2_cinta(ax, A, B, z, color, cerrada)
% AV2_CINTA  Superficie entre dos polilíneas A y B (n x 2) a la altura z (asfalto, bandas...).
    if nargin < 6, cerrada = false; end
    n = size(A,1);
    V = [A z*ones(n,1); B z*ones(n,1)];
    k = (1:n-1)';
    F = [k k+1 n+k+1 n+k];
    if cerrada, F = [F; n 1 n+1 2*n]; end
    h = patch('Parent', ax, 'Vertices', V, 'Faces', F, 'FaceColor', color, 'EdgeColor', 'none', ...
              'FaceLighting', 'none', 'HandleVisibility', 'off');
end
