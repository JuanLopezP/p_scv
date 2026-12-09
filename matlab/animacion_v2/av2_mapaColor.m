function rgb = av2_mapaColor(v, vmin, vmax, tipo)
% AV2_MAPACOLOR  Color para cada valor de v entre vmin y vmax (n x 3).
%   tipo = 'error'     -> verde (0) - amarillo - rojo (>= vmax)
%   tipo = 'velocidad' -> azul (lento) - cian - verde - amarillo - rojo (rápido)
    if nargin < 4, tipo = 'velocidad'; end
    switch tipo
        case 'error'
            anc = [0.20 0.85 0.35; 1.00 0.85 0.10; 1.00 0.20 0.20];
        otherwise
            anc = [0.15 0.35 0.95; 0.10 0.80 0.95; 0.25 0.85 0.35; 1.00 0.85 0.10; 1.00 0.25 0.20];
    end
    s = (v(:) - vmin) / max(vmax - vmin, eps);
    s = min(max(s, 0), 1);
    xa = linspace(0, 1, size(anc,1))';
    rgb = [interp1(xa, anc(:,1), s), interp1(xa, anc(:,2), s), interp1(xa, anc(:,3), s)];
end
