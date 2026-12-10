function av2_lineaMeta(ax, A, B, ancho, nCuadros)
% AV2_LINEAMETA  Línea a cuadros (salida/meta) pintada en el suelo entre los puntos A y B.
    if nargin < 4, ancho = 0.6; end
    if nargin < 5, nCuadros = 10; end
    d = (B - A);  L = norm(d);  u = d/L;  nrm = [-u(2) u(1)];
    V = [];  F = [];  C = [];
    for fila = 0:1
        for i = 0:nCuadros-1
            p0 = A + u*L*i/nCuadros + nrm*(fila-1)*ancho/2;
            p1 = A + u*L*(i+1)/nCuadros + nrm*(fila-1)*ancho/2;
            p2 = p1 + nrm*ancho/2;  p3 = p0 + nrm*ancho/2;
            b = size(V,1);
            V = [V; p0 0.006; p1 0.006; p2 0.006; p3 0.006]; %#ok<AGROW>
            F = [F; b+(1:4)]; %#ok<AGROW>
            if mod(i+fila,2), C = [C; 0.05 0.05 0.05]; else, C = [C; 0.97 0.97 0.97]; end %#ok<AGROW>
        end
    end
    patch('Parent', ax, 'Vertices', V, 'Faces', F, 'FaceVertexCData', C, 'FaceColor', 'flat', ...
          'EdgeColor', 'none', 'FaceLighting', 'none', 'HandleVisibility', 'off');
end
