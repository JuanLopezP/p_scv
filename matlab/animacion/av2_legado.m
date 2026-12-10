function args = av2_legado(args, posicionales)
% AV2_LEGADO  Traduce las llamadas de las animaciones antiguas al formato nuevo, para que los
%   .mlx sigan funcionando sin tocarlos.
%   - Argumentos posicionales antiguos (p. ej. animarE2(h, geom, p, 20, false, '', histCin)):
%     se convierten a pares 'nombre', valor según la lista 'posicionales'.
%   - 'paso'   -> se ignora (ahora el submuestreo es automático, a tiempo real).
%   - 'seguir' -> true: cámara por defecto de cada prueba; false: vista fija general.
%   - 'gif'    -> se ignora con un aviso (usa 'video', 'x.mp4').
    if nargin < 2, posicionales = {}; end
    if ~isempty(args) && ~ischar(args{1})
        n = 0;                 % posicionales al principio: no texto, o '' / '*.gif' en la casilla 'gif'
        while n < min(numel(args), numel(posicionales))
            a = args{n+1};
            if ischar(a) && ~(strcmp(posicionales{n+1}, 'gif') && (isempty(a) || ...
                    (numel(a) > 3 && strcmpi(a(end-3:end), '.gif'))))
                break
            end
            n = n + 1;
        end
        nv = {};
        for i = 1:n
            if ~isempty(args{i}), nv = [nv, posicionales(i), args(i)]; end %#ok<AGROW>
        end
        args = [nv, args(n+1:end)];
    end
    out = {};
    for i = 1:2:numel(args)-1
        nombre = args{i};  valor = args{i+1};
        switch nombre
            case 'paso'
                % sin efecto
            case 'seguir'
                if ~valor, out = [out, {'camara', 'general'}]; end %#ok<AGROW>
            case 'gif'
                if ~isempty(valor)
                    warning('animar:gif', 'La opción ''gif'' ya no existe: usa ''video'', ''nombre.mp4''.');
                end
            otherwise
                out = [out, {nombre, valor}]; %#ok<AGROW>
        end
    end
    args = out;
end
