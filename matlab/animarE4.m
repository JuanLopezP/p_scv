function animarE4(hist, p, varargin)
% ANIMARE4  Animación del ACC con coche líder (E4) a partir de simularE4.
%   animarE4(hist, p)                      -> mismas entradas obligatorias que animarE4
%   Opciones ('nombre', valor):
%     'camara', 'tv'            'tv' | 'lateral' | 'persecucion' | 'cenital'
%     'video', 'e4.mp4'  'fps', 30  'velocidad', 1  'foto', t  'fotoArchivo', 'x.png'
%     'resolucion', [1280 720]  'titulo'  'subtitulo'  'bucle'
%
%   Rojo = ego (tu coche, con ACC). Azul = líder (perfil liderVel).
%   Cinta en el asfalto entre los dos coches = separación, con el color de la política de
%   distancia de tu ACC: verde si gap >= d_des, naranja si d0 <= gap < d_des, rojo si gap < d0,
%   con d_des = d0 + h*v_ego (hist.d_des). Marca verde transversal = dónde "debería" estar el
%   ego (X_lider - d_des): referencia derivada de tus parámetros, no un resultado del profesor.
%   Ojo: hist.gap es distancia entre CG (X_lider - X_ego), no entre parachoques.
%   Luz de freno del líder: cuando su velocidad baja (dv/dt < -0.5 m/s^2).
%   'leyenda', false quita el panel de leyenda (qué es cada color).
%   'hud', false oculta todos los paneles (imagen limpia, p. ej. para la portada).
%   Acepta también las llamadas de la versión anterior ('seguir', 'paso', argumentos
%   posicionales): ver animacion/av2_legado.m.
%   Solo MATLAB base (sin toolboxes).

    op = struct('camara', 'tv', 'video', '', 'fps', 30, 'resolucion', [1280 720], 'velocidad', 1, ...
                'foto', [], 'fotoArchivo', 'E4_foto.png', 'titulo', 'E4 · CONTROL DE CRUCERO ADAPTATIVO', ...
                'subtitulo', '', 'bucle', false, 'hud', true, 'leyenda', true, 'cerrarAlGrabar', true, 'oculta', false);
    addpath(fullfile(fileparts(mfilename('fullpath')), 'animacion'));   % funciones av2_*
    op = av2_opciones(op, av2_legado(varargin, {'paso','seguir','gif'}));
    T = av2_tema();
    if isempty(op.subtitulo)
        op.subtitulo = sprintf('v_{set} = %g m/s · d_{des} = d_0 + h v = %g + %g·v · líder frena en t = 14 s', p.v_set, p.d0, p.h);
    end

    %% Datos
    dt = hist.t(2) - hist.t(1);
    D = av2_telemetria(hist, p);
    w = max(1, round(0.1/dt));
    aL = conv(gradient(hist.vl, dt), ones(1, w)/w, 'same');
    Xdes = hist.Xl - hist.d_des;

    %% Escena: carretera recta de dos carriles
    [fig, ax] = av2_escena('E4 · ACC v2', op.resolucion, op);
    Xmax = max(hist.Xl) + 40;  W = 3.6;
    av2_cesped(ax, [-40 Xmax+80], [-60 60], 10);
    av2_cinta(ax, [-30 W; Xmax W], [-30 -W; Xmax -W], 0, T.asfalto);
    av2_cinta(ax, [-30 W-0.25; Xmax W-0.25], [-30 W-0.40; Xmax W-0.40], 0.004, T.linea);     % bordes
    av2_cinta(ax, [-30 -W+0.40; Xmax -W+0.40], [-30 -W+0.25; Xmax -W+0.25], 0.004, T.linea);
    for x = -30:12:Xmax-6                                                               % eje discontinuo
        av2_cinta(ax, [x 0.07; x+5 0.07], [x -0.07; x+5 -0.07], 0.004, T.linea);
    end
    xb = 0:50:Xmax;                                                                     % hitos
    av2_conos(ax, [xb' (W+1.2)*ones(numel(xb),1)], T.naranja, 'grande');
    for x = 100:100:Xmax-20
        text(x, W+2.5, 1.2, sprintf(' %d m ', x), 'Parent', ax, 'Color', [1 1 1], ...
             'BackgroundColor', [0.1 0.1 0.12], 'FontWeight', 'bold', 'HorizontalAlignment', 'center');
    end
    set(ax, 'XLim', [-40 Xmax+80], 'YLim', [-60 60], 'ZLim', [-1 40]);
    yC = -W/2;                                                                          % carril derecho
    hGap = patch('Parent', ax, 'XData', NaN(1,4), 'YData', yC + [-0.6 -0.6 0.6 0.6], 'ZData', 0.006*ones(1,4), ...
                 'FaceColor', T.ok, 'FaceAlpha', 0.55, 'EdgeColor', 'none', 'FaceLighting', 'none');
    hDes = patch('Parent', ax, 'XData', NaN(1,4), 'YData', yC + [-1.5 -1.5 1.5 1.5], 'ZData', 0.009*ones(1,4), ...
                 'FaceColor', T.fantasma, 'EdgeColor', 'none', 'FaceLighting', 'none');
    hTxt = text(NaN, NaN, NaN, '', 'Parent', ax, 'Color', [1 1 1], 'FontWeight', 'bold', ...
                'HorizontalAlignment', 'center', 'BackgroundColor', [0 0 0]);
    ego = av2_coche(ax, p, T.coche1);
    lid = av2_coche(ax, p, T.coche2);

    %% HUD
    S.cab = av2_cabecera(fig, op.titulo, op.subtitulo, [0.012 0.85 0.56 0.135]);
    vmax = 10*ceil(max([hist.vx hist.vl])*3.6*1.15/10);
    S.dri = av2_hudConduccion(fig, [0.012 0.02 0.34 0.25], vmax, 0.5);
    refV = struct('y', p.v_set*3.6, 'color', [0.75 0.75 0.75], 'txt', 'v_{set}', 'estilo', ':');
    S.sv = av2_serie(fig, [0.70 0.43 0.288 0.40], 'VELOCIDADES', 'v [km/h]', hist.t, ...
                     {hist.vx*3.6, hist.vl*3.6}, [T.coche1; T.coche2], refV);
    refG = struct('y', p.d0, 'color', T.peligro, 'txt', 'd_0', 'estilo', '--');
    S.sg = av2_serie(fig, [0.70 0.02 0.288 0.40], 'SEPARACIÓN: REAL vs DESEADA', 'distancia [m]', hist.t, ...
                     {hist.gap, hist.d_des}, [T.acento; T.fantasma], refG);
    if op.leyenda
        it = {T.coche1, 'ego: tu coche con ACC', 'coche'; T.coche2, 'líder (perfil liderVel)', 'coche'; ...
              T.ok, 'separación \geq d_{des}', 'linea'; T.aviso, 'd_0 \leq separación < d_{des}', 'linea'; ...
              T.peligro, 'separación < d_0', 'linea'; T.fantasma, 'posición deseada (X_{líder} - d_{des})', 'linea'};
        av2_leyenda(fig, it);
    end
    S.avi = av2_aviso(fig);

    S.ax = ax;  S.op = op;  S.h = hist;  S.D = D;  S.ego = ego;  S.lid = lid;  S.aL = aL;  S.Xdes = Xdes;
    S.hGap = hGap;  S.hDes = hDes;  S.hTxt = hTxt;  S.yC = yC;  S.p = p;  S.cam = [];  S.kprev = 1;
    S.escena.centro = [Xmax/2 0];  S.escena.radio = Xmax/2;
    av2_reproducir(fig, hist.t, S, @dibujar, op);
end

%% ---------------------------------------------------------------------------------------------
function S = dibujar(S, k, dtSim)
    h = S.h;  D = S.D;  p = S.p;  T = av2_tema();
    kp = S.kprev;  S.kprev = k;
    S.ego = av2_moverCoche(S.ego, h.Xe(k), S.yC, 0, 0, h.Xe(k) - h.Xe(kp), D.freno(k) > 0.02, ...
                           av2_colorAssi('conduciendo', h.t(k)));
    S.lid = av2_moverCoche(S.lid, h.Xl(k), S.yC, 0, 0, h.Xl(k) - h.Xl(kp), S.aL(k) < -0.5, []);
    g = h.gap(k);
    if g >= h.d_des(k), c = T.ok; est = 'distancia OK';
    elseif g >= p.d0, c = T.aviso; est = 'más cerca de lo deseado';
    else, c = T.peligro; est = '¡por debajo de d_0!'; end
    xa = h.Xe(k) + 1.9;  xb = h.Xl(k) - 1.3;                 % de morro del ego a trasera del líder
    set(S.hGap, 'XData', [xa xb xb xa], 'FaceColor', c);
    set(S.hDes, 'XData', S.Xdes(k) + [-0.2 0.2 0.2 -0.2]);
    set(S.hTxt, 'Position', [(h.Xe(k) + h.Xl(k))/2, S.yC, 1.6], 'String', sprintf(' %.1f m ', g), 'BackgroundColor', 0.6*c);
    av2_actConduccion(S.dri, h.vx(k)*3.6, D.acel(k), D.freno(k), 0);
    av2_actSerie(S.sv, k);  av2_actSerie(S.sg, k);
    av2_actCabecera(S.cab, h.t(k), sprintf(['\\color[rgb]{%.2f %.2f %.2f}\\bullet ego %.0f km/h  ' ...
        '\\color[rgb]{%.2f %.2f %.2f}\\bullet líder %.0f km/h  \\color[rgb]{%.2f %.2f %.2f}gap %.1f m (deseado %.1f) · %s'], ...
        T.coche1, h.vx(k)*3.6, T.coche2, h.vl(k)*3.6, T.textoSec, g, h.d_des(k), est));
    if g <= 0
        av2_actAviso(S.avi, '¡COLISIÓN!', [0.75 0.05 0.05]);
    elseif S.aL(k) < -0.5
        av2_actAviso(S.avi, 'EL LÍDER FRENA', [0.70 0.35 0.0]);
    else
        av2_actAviso(S.avi, '');
    end
    if strcmp(S.op.camara, 'tv')
        % encuadre de los dos coches: la cámara se aleja cuando crece la separación
        d = max(g, 8);  xm = (h.Xe(k) + h.Xl(k))/2;
        set(S.ax, 'CameraPosition', [h.Xe(k) - 5 - 0.25*d, S.yC - 5 - 0.32*d, 2.5 + 0.22*d], ...
                  'CameraTarget', [xm, S.yC, 0.3], 'CameraViewAngle', 38, 'CameraUpVector', [0 0 1]);
    else
        S.cam = av2_camara(S.ax, S.op.camara, h.Xe(k), S.yC, 0, S.cam, dtSim, S.escena);
    end
end
