function animarE5(hist, centro, cono_izq, cono_der, obst, p, varargin)
% ANIMARE5  Animación de E5 (EKF + frenado de emergencia por TTC) a partir de simularE5.
%   animarE5(hist, centro, cono_izq, cono_der, obst, p)     -> mismas entradas que animarE5
%   Opciones ('nombre', valor): las mismas que animarE3 ('camara', 'video', 'fps',
%   'velocidad', 'foto', 'fotoArchivo', 'resolucion', 'titulo', 'subtitulo', 'sepConos',
%   'bucle') y además:
%     'nGps', 15        nº de fijos GPS recientes que se dibujan
%     'fantasma', true  dibuja el coche ESTIMADO por el EKF (translúcido, magenta)
%
%   Qué se ve:
%     coche rojo       = estado VERDADERO (planta)
%     coche magenta    = estado ESTIMADO por el EKF (lo que "ven" los controladores)
%     puntos naranjas  = últimos fijos GPS (ruidosos, 20 Hz)
%     barrera roja     = obstáculo (tamaño solo visual; el AEB usa su punto central)
%     luces ASSI       = amarillo intermitente conduciendo, azul intermitente al disparar el AEB
%   Gráficas: error de posición del EKF y TTC = d/v_x calculado con el estado ESTIMADO, igual
%   que en frenadoEmergencia (rango al centro del obstáculo / vx estimada, solo si está delante).
%   'leyenda', false quita el panel de leyenda (qué es cada color).
%   'hud', false oculta todos los paneles (imagen limpia, p. ej. para la portada).
%   Acepta también las llamadas de la versión anterior ('seguir', 'paso', argumentos
%   posicionales): ver animacion/av2_legado.m.
%   Solo MATLAB base (sin toolboxes).

    op = struct('camara', 'persecucion', 'video', '', 'fps', 30, 'resolucion', [1280 720], ...
                'velocidad', 1, 'foto', [], 'fotoArchivo', 'E5_foto.png', ...
                'titulo', 'E5 · EKF + FRENADA DE EMERGENCIA', 'subtitulo', '', 'sepConos', 3, ...
                'bucle', false, 'nGps', 15, 'fantasma', true, 'hud', true, 'leyenda', true, 'cerrarAlGrabar', true, 'oculta', false);
    addpath(fullfile(fileparts(mfilename('fullpath')), 'animacion'));   % funciones av2_*
    op = av2_opciones(op, av2_legado(varargin, {}));
    T = av2_tema();
    ctrl = av2_nombreControl(p);
    if isempty(op.subtitulo)
        op.subtitulo = sprintf('%s con estado estimado · GPS \\sigma = %.1f m · TTC < %.1f s', ...
                               ctrl, campoO(p, 'gps_sigma', NaN), campoO(p, 'ttc_umbral', NaN));
    end

    %% Datos
    D = av2_telemetria(hist, p);
    err = hypot(hist.X - hist.Xh, hist.Y - hist.Yh);
    dx = obst.X - hist.Xh;  dy = obst.Y - hist.Yh;
    delante = cos(hist.psih).*dx + sin(hist.psih).*dy > 0;
    ttc = hypot(dx, dy) ./ max(hist.vxh, 1e-3);
    ttc(~delante | hist.vxh <= 0.1) = Inf;
    ttcPlot = min(ttc, 8);
    kG = find(~isnan(hist.gps_X));
    k_aeb = find(hist.stop, 1);

    %% Escena
    [fig, ax] = av2_escena('E5 · EKF + AEB v2', op.resolucion, op);
    info = av2_pistaCerrada(ax, centro, cono_izq, cono_der, op.sepConos);
    set(ax, 'XLim', info.xr, 'YLim', info.yr, 'ZLim', [-1 60]);
    [~, io] = min(hypot(centro(:,1) - obst.X, centro(:,2) - obst.Y));
    j = mod(io, size(centro,1)) + 1;
    barrera(ax, obst.X, obst.Y, atan2(centro(j,2) - centro(io,2), centro(j,1) - centro(io,1)));
    E = av2_estela(ax, hist.X, hist.Y, [], [], T.coche1, 0.30);
    Eh = av2_estela(ax, hist.Xh, hist.Yh, [], [], T.ekf, 0.12, 0.011);
    car = av2_coche(ax, p, T.coche1);
    if op.fantasma, carE = av2_coche(ax, p, T.ekf, 0.40); else, carE = []; end
    hG = plot3(ax, NaN, NaN, NaN, 'o', 'MarkerSize', 6, 'MarkerFaceColor', T.naranja, ...
               'MarkerEdgeColor', [0.3 0.1 0], 'HandleVisibility', 'off');

    %% HUD
    S.cab = av2_cabecera(fig, op.titulo, op.subtitulo, [0.012 0.85 0.50 0.135]);
    S.dri = av2_hudConduccion(fig, [0.012 0.02 0.34 0.25], 10*ceil(max(hist.vx)*3.6*1.2/10), campoO(p, 'delta_max', 0.5));
    S.map = av2_minimapa(fig, [0.80 0.66 0.188 0.325], centro, [T.coche1; T.ekf], 'PISTA');
    [xo, yo] = S.map.f(obst.X, obst.Y);
    plot(S.map.ax, xo, yo, 'x', 'Color', T.peligro, 'MarkerSize', 10, 'LineWidth', 2.5);
    refE = struct('y', campoO(p, 'gps_sigma', 0.5), 'color', T.naranja, 'txt', '\sigma_{GPS}', 'estilo', '--');
    S.s1 = av2_serie(fig, [0.80 0.335 0.188 0.31], 'ERROR DEL EKF', '|p - p_{est}| [m]', hist.t, {err}, T.ekf, refE);
    refT = struct('y', campoO(p, 'ttc_umbral', 2), 'color', T.peligro, 'txt', 'umbral', 'estilo', '--');
    S.s2 = av2_serie(fig, [0.555 0.02 0.235 0.30], 'TTC QUE VE EL AEB', 'TTC [s]', hist.t, {ttcPlot}, T.acento, refT);
    if op.leyenda
        it = {T.coche1, 'coche REAL (planta)', 'coche'};
        if op.fantasma, it = [it; {T.ekf, 'coche ESTIMADO por el EKF (lo que ve el control)', 'fantasma'}]; end
        it = [it; {T.naranja, 'fijos GPS (ruido \sigma = 0.5 m)', 'punto'}; ...
              {[0.85 0.05 0.05], 'obstáculo', 'coche'}; {[0.15 0.45 1], 'luces azules: AEB activado', 'punto'}];
        av2_leyenda(fig, it);
    end
    S.avi = av2_aviso(fig);

    S.ax = ax;  S.op = op;  S.h = hist;  S.D = D;  S.car = car;  S.carE = carE;  S.E = E;  S.Eh = Eh;
    S.hG = hG;  S.kG = kG;  S.k_aeb = k_aeb;  S.err = err;  S.ttc = ttc;  S.obst = obst;
    S.cam = [];  S.kprev = 1;  S.escena.centro = mean(centro);  S.escena.radio = max(max(centro) - min(centro));
    av2_reproducir(fig, hist.t, S, @dibujar, op);
end

%% ---------------------------------------------------------------------------------------------
function S = dibujar(S, k, dtSim)
    h = S.h;  D = S.D;  T = av2_tema();
    ds = D.s(k) - D.s(S.kprev);  S.kprev = k;
    aeb = h.stop(k);  fin = k == numel(h.t);
    if fin && aeb, est = 'fin'; elseif aeb, est = 'emergencia'; else, est = 'conduciendo'; end
    S.car = av2_moverCoche(S.car, h.X(k), h.Y(k), h.psi(k), D.delta(k), ds, aeb || D.freno(k) > 0.02, ...
                           av2_colorAssi(est, h.t(k)));
    if ~isempty(S.carE)
        S.carE = av2_moverCoche(S.carE, h.Xh(k), h.Yh(k), h.psih(k), D.delta(k), ds, false, []);
    end
    av2_actEstela(S.E, k);  av2_actEstela(S.Eh, k);
    g = S.kG(S.kG <= k);  g = g(max(1, end - S.op.nGps + 1):end);
    set(S.hG, 'XData', h.gps_X(g), 'YData', h.gps_Y(g), 'ZData', 0.05*ones(size(g)));
    av2_actConduccion(S.dri, h.vx(k)*3.6, D.acel(k), max(D.freno(k), double(aeb)), D.delta(k));
    w = 1:max(1, round(0.05/(h.t(2)-h.t(1)))):k;
    av2_actMinimapa(S.map, 1, h.X(k), h.Y(k), h.psi(k), h.X(w), h.Y(w));
    av2_actMinimapa(S.map, 2, h.Xh(k), h.Yh(k), h.psih(k));
    av2_actSerie(S.s1, k);  av2_actSerie(S.s2, k);
    if isfinite(S.ttc(k)), tt = sprintf('%.1f s', S.ttc(k)); else, tt = '\infty'; end
    av2_actCabecera(S.cab, h.t(k), sprintf(['\\color[rgb]{%.2f %.2f %.2f}\\bullet real  ' ...
        '\\color[rgb]{%.2f %.2f %.2f}\\bullet EKF  \\color[rgb]{%.2f %.2f %.2f}error %.2f m · obstáculo a %.1f m · TTC %s'], ...
        T.coche1, T.ekf, T.texto, S.err(k), h.d_obs(k), tt));
    if aeb && fin
        av2_actAviso(S.avi, sprintf('PARADO a %.1f m del obstáculo', h.d_obs(k)), [0.05 0.45 0.15]);
    elseif aeb
        av2_actAviso(S.avi, '¡AEB! FRENADA DE EMERGENCIA', [0.75 0.05 0.05]);
    else
        av2_actAviso(S.avi, '');
    end
    S.cam = av2_camara(S.ax, S.op.camara, h.X(k), h.Y(k), h.psi(k), S.cam, dtSim, S.escena);
end

function barrera(ax, X, Y, rumbo)
% Barrera roja y blanca de 1.6 m x 0.5 m x 0.9 m, perpendicular a la pista (solo visual).
    n = 6;  ys = linspace(-0.8, 0.8, n+1);  V = [];  F = [];  C = [];
    for i = 1:n
        [Xc, Yc, Zc] = ndgrid([-0.25 0.25], ys([i i+1]), [0 0.9]);
        b = size(V,1);
        V = [V; Xc(:) Yc(:) Zc(:)]; %#ok<AGROW>
        F = [F; [1 2 4 3; 5 6 8 7; 1 2 6 5; 3 4 8 7; 1 3 7 5; 2 4 8 6] + b]; %#ok<AGROW>
        if mod(i,2), c = [0.85 0.05 0.05]; else, c = [0.97 0.97 0.97]; end
        C = [C; repmat(c, 6, 1)]; %#ok<AGROW>
    end
    c = cos(rumbo);  s = sin(rumbo);
    Vg = [X + c*V(:,1) - s*V(:,2), Y + s*V(:,1) + c*V(:,2), V(:,3)];
    patch('Parent', ax, 'Vertices', Vg, 'Faces', F, 'FaceVertexCData', C, 'FaceColor', 'flat', ...
          'EdgeColor', 'none', 'FaceLighting', 'flat', 'HandleVisibility', 'off');
end

function v = campoO(s, f, def)
    if isfield(s, f), v = s.(f); else, v = def; end
end
