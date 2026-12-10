function animarE3(hist, centro, cono_izq, cono_der, p, varargin)
% ANIMARE3  Animación del Autocross (E3) estilo retransmisión, a partir de simularE3.
%   animarE3(hist, centro, cono_izq, cono_der, p)          -> mismas entradas que animarE3
%   Opciones ('nombre', valor):
%     'hist2', h2               segundo coche para comparar (p. ej. otro controlador), translúcido
%     'nombres', {'MPC','PP'}   nombres de los dos coches (por defecto, el controlador de p)
%     'camara', 'persecucion'   'persecucion' | 'tv' | 'cenital' | 'general'
%     'video', 'e3.mp4'         graba un vídeo (una pasada) y cierra la ventana
%     'fps', 30                 fotogramas por segundo del vídeo
%     'velocidad', 1            1 = tiempo real, 0.5 = cámara lenta, 2 = doble
%     'foto', 12                guarda una imagen del instante t = 12 s (portada) y termina
%     'fotoArchivo', 'x.png'    nombre de esa imagen
%     'resolucion', [1280 720]  tamaño de la ventana y del vídeo (píxeles)
%     'colorTraza', 'error'     estela del coche 1 coloreada por |e_ct| ('error'), por
%                               velocidad ('velocidad') o de un color ('solido')
%     'Ld', 4.1                 dibuja el punto objetivo a Ld m (solo si p.elegir_modelo = 1, PP)
%     'titulo', 'subtitulo'     textos de la cabecera
%     'sepConos', 3             separación VISUAL de los conos [m]
%     'bucle', false            repetir hasta cerrar la ventana
%
%   Usa hist.t, X, Y, psi, vx, ect (salida de simularE3). Si hist trae delta (simularE3_conDelta)
%   el volante y las ruedas usan el real; si no, se estima con la cinemática (ver av2_telemetria).
%   Colores de la estela por error: verde = centrado, rojo = en la línea de conos o fuera.
%   Lo que es solo visual: forma del coche, separación de conos, sombra, luces ASSI.
%   'leyenda', false quita el panel de leyenda (qué es cada color).
%   'hud', false oculta todos los paneles (imagen limpia, p. ej. para la portada).
%   Acepta también las llamadas de la versión anterior ('seguir', 'paso', argumentos
%   posicionales): ver animacion/av2_legado.m.
%   Solo MATLAB base (sin toolboxes).

    op = struct('hist2', [], 'nombres', {{}}, 'camara', 'persecucion', 'video', '', 'fps', 30, ...
                'resolucion', [1280 720], 'velocidad', 1, 'foto', [], 'fotoArchivo', 'E3_foto.png', ...
                'titulo', 'E3 · AUTOCROSS', 'subtitulo', '', 'colorTraza', 'error', 'Ld', [], ...
                'sepConos', 3, 'bucle', false, 'hud', true, 'leyenda', true, 'cerrarAlGrabar', true, 'oculta', false);
    addpath(fullfile(fileparts(mfilename('fullpath')), 'animacion'));   % funciones av2_*
    op = av2_opciones(op, av2_legado(varargin, {}));
    T = av2_tema();
    if ~isempty(op.Ld) && isfield(p, 'elegir_modelo') && p.elegir_modelo ~= 1
        op.Ld = [];          % el punto objetivo solo tiene sentido con Pure Pursuit
    end
    hay2 = ~isempty(op.hist2);
    ctrl = av2_nombreControl(p);
    if isempty(op.nombres), op.nombres = {ctrl, 'comparado'}; end
    if isempty(op.subtitulo)
        op.subtitulo = ctrl;
        if isfield(p, 'v_set'), op.subtitulo = sprintf('%s · v_{set} = %g m/s (%.0f km/h)', ctrl, p.v_set, p.v_set*3.6); end
        if hay2, op.subtitulo = sprintf('%s  vs  %s', op.nombres{1}, op.nombres{2}); end
    end

    %% Datos
    H = {hist};  if hay2, H{2} = op.hist2; end
    nC = numel(H);  col = [T.coche1; T.coche2];
    for i = 1:nC, Dd{i} = av2_telemetria(H{i}, p); end %#ok<AGROW>
    [~, il] = max(cellfun(@(h) h.t(end), H));  tt = H{il}.t;     % reloj = la simulación más larga

    %% Escena
    [fig, ax] = av2_escena('E3 · Autocross v2', op.resolucion, op);
    info = av2_pistaCerrada(ax, centro, cono_izq, cono_der, op.sepConos);
    semi = info.semi;
    set(ax, 'XLim', info.xr, 'YLim', info.yr, 'ZLim', [-1 60]);
    switch op.colorTraza
        case 'error',     E{1} = av2_estela(ax, hist.X, hist.Y, abs(hist.ect), [0 semi], 'error');
        case 'velocidad', E{1} = av2_estela(ax, hist.X, hist.Y, hist.vx, [min(hist.vx) max(hist.vx)], 'velocidad');
        otherwise,        E{1} = av2_estela(ax, hist.X, hist.Y, [], [], T.coche1);
    end
    if hay2, E{2} = av2_estela(ax, op.hist2.X, op.hist2.Y, [], [], T.coche2, 0.18, 0.01); end
    car{1} = av2_coche(ax, p, T.coche1);
    if hay2, car{2} = av2_coche(ax, p, T.coche2, 0.55); end
    if ~isempty(op.Ld)
        hObj  = plot3(ax, NaN, NaN, NaN, 'o', 'MarkerSize', 10, 'MarkerFaceColor', T.naranja, 'MarkerEdgeColor', 'w', 'LineWidth', 1.5);
        hRayo = plot3(ax, NaN, NaN, NaN, '-', 'Color', T.naranja, 'LineWidth', 2);
    end

    %% HUD
    S.cab = av2_cabecera(fig, op.titulo, op.subtitulo);
    vmax = 10*ceil(max(cellfun(@(h) max(h.vx), H))*3.6*1.2/10);
    S.dri = av2_hudConduccion(fig, [0.012 0.02 0.34 0.25], vmax, campoO(p, 'delta_max', 0.5));
    S.map = av2_minimapa(fig, [0.80 0.66 0.188 0.325], centro, col(1:nC,:), 'PISTA');
    S.gg  = av2_gg(fig, [0.80 0.335 0.188 0.31], p.mu_d, p.g, op.nombres(1:nC), col(1:nC,:));
    refs = struct('y', {semi, -semi, 0}, 'color', {T.amarillo, T.azul, [0.6 0.6 0.6]}, ...
                  'txt', {'conos', 'conos', ''}, 'estilo', {'--', '--', ':'});
    Ys = cellfun(@(h) h.ect(:)', H, 'UniformOutput', false);
    Ts = cellfun(@(h) h.t(:)', H, 'UniformOutput', false);
    S.ser = av2_serie(fig, [0.555 0.02 0.235 0.30], 'ERROR LATERAL  e_{ct}', 'e_{ct} [m]', Ts, Ys, col(1:nC,:), refs);
    if op.leyenda
        it = {T.coche1, op.nombres{1}, 'coche'};
        if hay2, it = [it; {T.coche2, op.nombres{2}, 'fantasma'}]; end
        switch op.colorTraza
            case 'error',     it = [it; {[], 'estela: |e_{ct}| (verde 0, rojo en conos)', 'error'}];
            case 'velocidad', it = [it; {[], 'estela: velocidad (azul lento, rojo rápido)', 'velocidad'}];
        end
        if ~isempty(op.Ld), it = [it; {T.naranja, sprintf('punto objetivo PP (L_d = %.1f m)', op.Ld), 'punto'}]; end
        it = [it; {T.azul, 'conos izquierda', 'punto'}; {T.amarillo, 'conos derecha', 'punto'}];
        av2_leyenda(fig, it);
    end
    S.avi = av2_aviso(fig);

    %% Estado para el bucle
    S.ax = ax;  S.op = op;  S.H = H;  S.D = Dd;  S.car = car;  S.E = E;  S.nC = nC;  S.semi = semi;
    S.col = col;  S.cam = [];  S.centro = centro;  S.escena.centro = mean(centro);
    S.escena.radio = max(max(centro) - min(centro));
    S.kprev = ones(1, nC);
    if ~isempty(op.Ld), S.hObj = hObj;  S.hRayo = hRayo; end
    av2_reproducir(fig, tt, S, @dibujar, op);
end

%% ---------------------------------------------------------------------------------------------
function S = dibujar(S, k, dtSim)
    T = av2_tema();
    txtInfo = '';
    for i = 1:S.nC
        h = S.H{i};  D = S.D{i};
        ki = min(k, numel(h.t));
        fin = ki == numel(h.t);
        ds = D.s(ki) - D.s(S.kprev(i));  S.kprev(i) = ki;
        S.car{i} = av2_moverCoche(S.car{i}, h.X(ki), h.Y(ki), h.psi(ki), D.delta(ki), ds, ...
                                  D.freno(ki) > 0.02, av2_colorAssi(ternario(fin, 'fin', 'conduciendo'), h.t(ki)));
        av2_actEstela(S.E{i}, ki);
        w = max(1, ki - round(1.5/(h.t(2)-h.t(1)))):max(1, round(0.05/(h.t(2)-h.t(1)))):ki;
        av2_actGG(S.gg, i, D.ax(w), D.ay(w));
        w2 = 1:max(1, round(0.05/(h.t(2)-h.t(1)))):ki;
        av2_actMinimapa(S.map, i, h.X(ki), h.Y(ki), h.psi(ki), h.X(w2), h.Y(w2));
        txtInfo = [txtInfo sprintf('\\color[rgb]{%.2f %.2f %.2f}\\bullet %s  \\color[rgb]{%.2f %.2f %.2f}e = %+.2f m   ', ...
                   S.col(i,:), S.op.nombres{i}, T.texto, h.ect(ki))]; %#ok<AGROW>
        kk(i) = ki; %#ok<AGROW>
    end
    av2_actSerie(S.ser, kk);
    h = S.H{1};  D = S.D{1};  k1 = kk(1);
    av2_actConduccion(S.dri, h.vx(k1)*3.6, D.acel(k1), D.freno(k1), D.delta(k1));
    av2_actCabecera(S.cab, h.t(k1), txtInfo);
    if ~isempty(S.op.Ld)
        [xo, yo] = puntoObjetivo(S.centro, h.X(k1), h.Y(k1), S.op.Ld);
        set(S.hObj, 'XData', xo, 'YData', yo, 'ZData', 0.3);
        set(S.hRayo, 'XData', [h.X(k1) xo], 'YData', [h.Y(k1) yo], 'ZData', [0.3 0.3]);
    end
    % avisos
    if k1 == numel(h.t)
        av2_actAviso(S.avi, sprintf('VUELTA COMPLETADA · %.1f s', h.t(end)), [0.05 0.45 0.15]);
    elseif abs(h.ect(k1)) > S.semi
        av2_actAviso(S.avi, '¡FUERA DE CONOS!', [0.75 0.05 0.05]);
    else
        av2_actAviso(S.avi, '');
    end
    S.cam = av2_camara(S.ax, S.op.camara, h.X(k1), h.Y(k1), h.psi(k1), S.cam, dtSim, S.escena);
end

function [xo, yo] = puntoObjetivo(c, X, Y, Ld)
% Primer punto de la línea central, por delante del más cercano, a >= Ld del CG (aprox.).
    [~, i0] = min(hypot(c(:,1)-X, c(:,2)-Y));
    n = size(c,1);
    for j = 0:n-1
        i = mod(i0 - 1 + j, n) + 1;
        if hypot(c(i,1)-X, c(i,2)-Y) >= Ld, break; end
    end
    xo = c(i,1);  yo = c(i,2);
end

function v = campoO(s, f, def)
    if isfield(s, f), v = s.(f); else, v = def; end
end

function out = ternario(c, a, b)
    if c, out = a; else, out = b; end
end
