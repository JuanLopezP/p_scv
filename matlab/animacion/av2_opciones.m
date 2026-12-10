function op = av2_opciones(op, args)
% AV2_OPCIONES  Lee pares 'nombre', valor sobre una estructura de opciones por defecto.
%   Da error si el nombre no existe (así una errata no pasa desapercibida).
    if mod(numel(args), 2) ~= 0
        error('av2:opciones', 'Las opciones van por pares ''nombre'', valor.');
    end
    for i = 1:2:numel(args)
        nombre = args{i};
        if ~ischar(nombre) || ~isfield(op, nombre)
            validas = strjoin(fieldnames(op)', ', ');
            error('av2:opciones', 'Opción desconocida: %s. Válidas: %s', num2str(nombre), validas);
        end
        op.(nombre) = args{i+1};
    end
end
