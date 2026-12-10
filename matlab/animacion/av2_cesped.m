function av2_cesped(ax, xr, yr, franja)
% AV2_CESPED  Suelo de césped a franjas (como recién cortado) en el rectángulo xr x yr.
    if nargin < 4, franja = 8; end
    T = av2_tema();
    xs = xr(1):franja:xr(2)+franja;
    n = numel(xs) - 1;
    V = zeros(4*n, 3);  F = zeros(n, 4);  C = zeros(n, 3);
    for i = 1:n
        V(4*i-3:4*i,:) = [xs(i) yr(1) -0.03; xs(i+1) yr(1) -0.03; xs(i+1) yr(2) -0.03; xs(i) yr(2) -0.03];
        F(i,:) = 4*i-3:4*i;
        if mod(i,2), C(i,:) = T.cesped1; else, C(i,:) = T.cesped2; end
    end
    patch('Parent', ax, 'Vertices', V, 'Faces', F, 'FaceVertexCData', C, 'FaceColor', 'flat', ...
          'EdgeColor', 'none', 'FaceLighting', 'none', 'HandleVisibility', 'off');
end
