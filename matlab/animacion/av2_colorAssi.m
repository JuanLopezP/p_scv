function c = av2_colorAssi(estado, t)
% AV2_COLORASSI  Color de las luces ASSI (Autonomous System Status Indicators) del coche.
%   Según el reglamento FS Driverless (compruébalo en el handbook de tu año):
%     'conduciendo' -> amarillo intermitente     'emergencia' -> azul intermitente
%     'fin'         -> azul fijo                 'listo'      -> amarillo fijo
%   Intermitencia a 2.5 Hz (el reglamento pide entre 2 y 5 Hz).
    on = mod(t, 0.4) < 0.2;
    am = [1 0.85 0.05];  az = [0.15 0.45 1];  off = [0.3 0.3 0.3];
    switch estado
        case 'conduciendo', if on, c = am; else, c = off; end
        case 'emergencia',  if on, c = az; else, c = off; end
        case 'fin',         c = az;
        case 'listo',       c = am;
        otherwise,          c = [];
    end
end
