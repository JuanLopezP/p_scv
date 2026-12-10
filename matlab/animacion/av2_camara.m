function st = av2_camara(ax, modo, X, Y, psi, st, dtSim, escena)
% AV2_CAMARA  Coloca la cámara. Guarda en st el rumbo suavizado de la cámara (filtro de 1er
%   orden, tau = 0.4 s) para que no "tiemble" con el coche.
%   modo: 'persecucion'  detrás y por encima del coche (videojuego)
%         'tv'           3/4 trasero elevado, más abierto (retransmisión)
%         'lateral'      travelling lateral (rectas: E1, E4)
%         'cenital'      desde arriba, siguiendo al coche
%         'general'      fija, toda la escena (escena.centro, escena.radio)
    if isempty(st) || ~isfield(st, 'yaw')
        st.yaw = psi;
    else
        a = 1 - exp(-max(dtSim, 0)/0.4);
        st.yaw = st.yaw + a*atan2(sin(psi - st.yaw), cos(psi - st.yaw));
    end
    c = cos(st.yaw);  s = sin(st.yaw);
    switch modo
        case 'persecucion'
            pos = [X - 7.5*c, Y - 7.5*s, 2.6];   tgt = [X + 5*c, Y + 5*s, 0.4];   va = 42;
        case 'tv'
            b = st.yaw - 0.55;
            pos = [X - 13*cos(b), Y - 13*sin(b), 6.5];   tgt = [X + 3*c, Y + 3*s, 0.3];   va = 38;
        case 'lateral'
            pos = [X + 1.5*c + 14*s, Y + 1.5*s - 14*c, 3.2];   tgt = [X + 2*c, Y + 2*s, 0.5];   va = 40;
        case 'cenital'
            pos = [X - 0.01*c, Y - 0.01*s, 45];   tgt = [X, Y, 0];   va = 45;
        otherwise   % 'general'
            ctr = escena.centro;  R = escena.radio;
            pos = [ctr(1) - 0.15*R, ctr(2) - 1.25*R, 0.85*R];   tgt = [ctr(1), ctr(2) - 0.08*R, 0];   va = 50;
    end
    set(ax, 'CameraPosition', pos, 'CameraTarget', tgt, 'CameraViewAngle', va);
    if strcmp(modo, 'cenital')
        set(ax, 'CameraUpVector', [c s 0]);
    else
        set(ax, 'CameraUpVector', [0 0 1]);
    end
end
