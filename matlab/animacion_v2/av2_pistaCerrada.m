function info = av2_pistaCerrada(ax, centro, cono_izq, cono_der, sepConos)
% AV2_PISTACERRADA  Césped + asfalto + conos azules (izq) y amarillos (der) + línea de salida.
%   info = av2_pistaCerrada(ax, centro, cono_izq, cono_der, sepConos)
%   Convención FS: azul a la izquierda, amarillo a la derecha del sentido de marcha (la misma
%   que usan generarPista y tus animaciones anteriores). sepConos: separación visual [m].
    if nargin < 5 || isempty(sepConos), sepConos = 3; end
    T = av2_tema();
    todos = [cono_izq; cono_der];
    xr = [min(todos(:,1)) max(todos(:,1))] + [-60 60];
    yr = [min(todos(:,2)) max(todos(:,2))] + [-60 60];
    av2_cesped(ax, xr, yr);
    % asfalto: un poco más ancho que la línea de conos
    nI = cono_izq - centro;  nI = nI ./ max(hypot(nI(:,1), nI(:,2)), eps);
    nD = cono_der - centro;  nD = nD ./ max(hypot(nD(:,1), nD(:,2)), eps);
    av2_cinta(ax, cono_izq + 0.9*nI, cono_der + 0.9*nD, 0, T.asfalto, true);
    % conos
    iI = av2_submuestrear(cono_izq, sepConos, true);
    iD = av2_submuestrear(cono_der, sepConos, true);
    av2_conos(ax, cono_izq(iI(2:end),:), T.azul, 'peq');
    av2_conos(ax, cono_der(iD(2:end),:), T.amarillo, 'peq');
    % salida: conos naranjas grandes a ambos lados + línea a cuadros
    av2_conos(ax, [cono_izq(1,:) + 0.5*nI(1,:); cono_der(1,:) + 0.5*nD(1,:)], T.naranja, 'grande');
    av2_lineaMeta(ax, cono_der(1,:), cono_izq(1,:), 0.6, 8);
    info.xr = xr;  info.yr = yr;
    info.semi = median(hypot(cono_izq(:,1)-centro(:,1), cono_izq(:,2)-centro(:,2)));
end
