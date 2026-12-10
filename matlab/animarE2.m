function animarE2(hist, geom, p, varargin)
% ANIMARE2  Animación del skidpad (E2) a partir de simularE2.
%   animarE2(histDin, geom, p)                   -> mismas entradas obligatorias que animarE2
%   Opciones ('nombre', valor):
%     'histCin', histCin        añade el coche del modelo cinemático (azul, translúcido)
%     'camara', 'general'       'general' | 'tv' | 'persecucion' | 'cenital'
%     'video', 'e2.mp4'  'fps', 30  'velocidad', 1  'foto', t  'fotoArchivo', 'x.png'
%     'resolucion', [1280 720]  'titulo'  'subtitulo'  'bucle'
%
%   Rojo = modelo dinámico (hist), azul = cinemático (histCin). Línea blanca discontinua en el
%   suelo = círculo ideal de radio geom.R. Conos azules en R_in y amarillos en R_out (16 y 13
%   por círculo como en el reglamento FS; su número es solo visual).
%   Panel "AGARRE POR EJE": |F_y|/(mu F_z) de cada eje, recalculado como en pasoDinamico
%   (neumático lineal + saturación). 100 % = eje saturado. Si satura antes el delantero, el coche
%   subvira y abre el radio: es lo que explica que el dinámico no siga el círculo de Ackermann.
%   a_y = v_x r es exacta solo en régimen estacionario (aquí lo es casi todo el tiempo).
%   Ojo: la planta es plana (sin balanceo ni transferencia de carga).
%   'leyenda', false quita el panel de leyenda (qué es cada color).
%   'hud', false oculta todos los paneles (imagen limpia, p. ej. para la portada).
%   Acepta también las llamadas de la versión anterior ('seguir', 'paso', argumentos
%   posicionales): ver animacion/av2_legado.m.
%   Solo MATLAB base (sin toolboxes).

    op = struct('histCin', [], 'camara', 'general', 'video', '', 'fps', 30, 'resolucion', [1280 720], ...
                'velocidad', 1, 'foto', [], 'fotoArchivo', 'E2_foto.png', 'titulo', 'E2 · SKIDPAD', ...
                'subtitulo', '', 'bucle', false, 'hud', true, 'leyenda', true, 'cerrarAlGrabar', true, 'oculta', false);
    addpath(fullfile(fileparts(mfilename('fullpath')), 'animacion'));   % funciones av2_*
    op = av2_opciones(op, av2_legado(varargin, {'paso','seguir','gif','histCin'}));
    T = av2_tema();
    hayCin = ~isempty(op.histCin);
    L = p.ld + p.lt;
    if isempty(op.subtitulo)
        op.subtitulo = sprintf('R = %.2f m · \\delta Ackermann = %.1f° · v = %.1f m/s', ...
                               geom.R, atan(L/geom.R)*180/pi, mean(hist.vx));
    end

    %% Datos
    H = {hist};  if hayCin, H{2} = op.histCin; end
    nC = numel(H);  col = [T.coche1; T.coche2];
    for i = 1:nC
        Dd{i} = av2_telemetria(H{i}, p); %#ok<AGROW>
        Dd{i}.rad = hypot(H{i}.X, H{i}.Y);
    end
    Fzd = p.m*p.g*p.lt/L;  Fzt = p.m*p.g*p.ld/L;
    usoD = min(abs(p.Cad*hist.af)/(p.mu_d*Fzd), 1);
    usoT = min(abs(p.Cat*hist.ar)/(p.mu_t*Fzt), 1);
    tt = hist.t;  if hayCin && op.histCin.t(end) > tt(end), tt = op.histCin.t; end

    %% Escena
    [fig, ax] = av2_escena('E2 · Skidpad v2', op.resolucion, op);
    Rm = geom.R_out + 25;
    av2_cesped(ax, [-Rm Rm], [-Rm Rm], 6);
    th = linspace(0, 2*pi, 121)';  th(end) = [];
    c = [cos(th) sin(th)];
    av2_cinta(ax, (geom.R_out + 1.2)*c, max(geom.R_in - 1.2, 0.5)*c, 0, T.asfalto, true);
    % círculo ideal discontinuo
    for j = 1:2:numel(th)-1
        a = th(j:j+1);
        av2_cinta(ax, (geom.R+0.05)*[cos(a) sin(a)], (geom.R-0.05)*[cos(a) sin(a)], 0.004, [0.92 0.92 0.92]);
    end
    ai = linspace(0, 2*pi, 17)';  ai(end) = [];  ao = linspace(0, 2*pi, 14)';  ao(end) = [];
    av2_conos(ax, geom.R_in*[cos(ai) sin(ai)], T.azul, 'peq');
    av2_conos(ax, geom.R_out*[cos(ao + 0.12) sin(ao + 0.12)], T.amarillo, 'peq');
    av2_lineaMeta(ax, [0 -geom.R_out], [0 -geom.R_in], 0.5, 6);
    set(ax, 'XLim', [-Rm Rm], 'YLim', [-Rm Rm], 'ZLim', [-1 40]);
    E{1} = av2_estela(ax, hist.X, hist.Y, [], [], T.coche1, 0.25);
    car{1} = av2_coche(ax, p, T.coche1);
    if hayCin
        E{2} = av2_estela(ax, op.histCin.X, op.histCin.Y, [], [], T.coche2, 0.15, 0.01);
        car{2} = av2_coche(ax, p, T.coche2, 0.45);
    end

    %% HUD
    S.cab = av2_cabecera(fig, op.titulo, op.subtitulo);
    S.dri = av2_hudConduccion(fig, [0.012 0.02 0.34 0.25], 10*ceil(max(hist.vx)*3.6*1.4/10), campoO(p, 'delta_max', 0.5));
    S.gg  = av2_gg(fig, [0.80 0.335 0.188 0.31], p.mu_d, p.g, {'din', 'cin'}, col);
    [xa, ya] = deal(S.gg.c(1) + mean(hist.vx)^2/geom.R/p.g*S.gg.esc, S.gg.c(2));
    plot(S.gg.ax, xa, ya, 'd', 'MarkerSize', 9, 'MarkerEdgeColor', T.ok, 'LineWidth', 1.5);
    av2_texto(S.gg.ax, xa, ya - 0.08, 'v^2/R', 0.06, T.ok, 'HorizontalAlignment', 'center');
    S.agr = agarre(fig, [0.80 0.66 0.188 0.325]);
    refs = struct('y', {geom.R_in, geom.R_out, geom.R}, 'color', {T.azul, T.amarillo, [0.9 0.9 0.9]}, ...
                  'txt', {'R_{in}', 'R_{out}', 'R'}, 'estilo', {'-', '-', ':'});
    Ys = cellfun(@(d) d.rad, Dd, 'UniformOutput', false);
    Ts = cellfun(@(h) h.t, H, 'UniformOutput', false);
    S.ser = av2_serie(fig, [0.555 0.02 0.235 0.30], 'RADIO RESPECTO AL CENTRO', 'r [m]', Ts, Ys, col(1:nC,:), refs);
    if op.leyenda
        it = {T.coche1, 'modelo dinámico (pasoDinamico)', 'coche'};
        if hayCin, it = [it; {T.coche2, 'modelo cinemático (pasoCinematico)', 'fantasma'}]; end
        it = [it; {[0.92 0.92 0.92], 'círculo ideal (radio R)', 'discont'}; ...
              {T.azul, 'conos interiores (R_{in})', 'punto'}; {T.amarillo, 'conos exteriores (R_{out})', 'punto'}];
        av2_leyenda(fig, it);
    end
    S.avi = av2_aviso(fig);

    S.ax = ax;  S.op = op;  S.H = H;  S.D = Dd;  S.car = car;  S.E = E;  S.nC = nC;  S.col = col;
    S.geom = geom;  S.usoD = usoD;  S.usoT = usoT;  S.cam = [];  S.kprev = ones(1, nC);
    S.escena.centro = [0 0];  S.escena.radio = 1.6*geom.R_out;
    av2_reproducir(fig, tt, S, @dibujar, op);
end

%% ---------------------------------------------------------------------------------------------
function S = dibujar(S, k, dtSim)
    T = av2_tema();
    for i = 1:S.nC
        h = S.H{i};  D = S.D{i};  ki = min(k, numel(h.t));
        S.car{i} = av2_moverCoche(S.car{i}, h.X(ki), h.Y(ki), h.psi(ki), D.delta(ki), D.s(ki) - D.s(S.kprev(i)), ...
                                  false, av2_colorAssi('conduciendo', h.t(ki)));
        S.kprev(i) = ki;  kk(i) = ki; %#ok<AGROW>
        av2_actEstela(S.E{i}, ki);
        w = max(1, ki - round(1/(h.t(2)-h.t(1)))):max(1, round(0.05/(h.t(2)-h.t(1)))):ki;
        av2_actGG(S.gg, i, D.ax(w), D.ay(w));
    end
    h = S.H{1};  D = S.D{1};  k1 = kk(1);
    av2_actSerie(S.ser, kk);
    av2_actConduccion(S.dri, h.vx(k1)*3.6, D.acel(k1), D.freno(k1), D.delta(k1));
    actAgarre(S.agr, S.usoD(k1), S.usoT(k1));
    nv = sum(h.tVueltas <= h.t(k1));
    tv = h.t(k1) - [0 h.tVueltas(1:nv)];  tv = tv(end);
    info = sprintf('vuelta %d · %.2f s en esta vuelta · radio %.2f m (ideal %.2f)', nv + 1, tv, D.rad(k1), S.geom.R);
    av2_actCabecera(S.cab, h.t(k1), info);
    if D.rad(k1) > S.geom.R_out || D.rad(k1) < S.geom.R_in
        av2_actAviso(S.avi, '¡FUERA DEL CARRIL!', [0.75 0.05 0.05]);
    elseif nv >= 2 && h.t(k1) < h.tVueltas(2) + 2.5
        av2_actAviso(S.avi, sprintf('2ª VUELTA (cronometrada): %.2f s', h.tVueltas(2) - h.tVueltas(1)), [0.05 0.30 0.60]);
    else
        av2_actAviso(S.avi, '');
    end
    S.cam = av2_camara(S.ax, S.op.camara, h.X(k1), h.Y(k1), h.psi(k1), S.cam, dtSim, S.escena);
end

function A = agarre(fig, pos)
% Dos barras horizontales: uso del agarre lateral del eje delantero y del trasero.
    T = av2_tema();
    [ax, ar] = av2_panel(fig, pos, 'AGARRE LATERAL POR EJE');
    A.x0 = 0.10;  A.w = ar - 0.40;  A.y = [0.58 0.25];  A.hb = 0.12;
    nom = {'delantero', 'trasero'};
    for i = 1:2
        av2_texto(ax, A.x0, A.y(i) + A.hb + 0.06, nom{i}, 0.08, T.textoSec);
        patch('Parent', ax, 'XData', A.x0 + [0 A.w A.w 0], 'YData', A.y(i) + [0 0 A.hb A.hb], 'FaceColor', [0.22 0.23 0.26], 'EdgeColor', 'none');
        A.b(i) = patch('Parent', ax, 'XData', A.x0 + [0 0 0 0], 'YData', A.y(i) + [0 0 A.hb A.hb], 'FaceColor', T.ok, 'EdgeColor', 'none');
        A.t(i) = av2_texto(ax, A.x0 + A.w + 0.04, A.y(i) + A.hb/2, '', 0.10, T.texto, 'VerticalAlignment', 'middle');
    end
end

function actAgarre(A, uD, uT)
    T = av2_tema();  u = [uD uT];
    for i = 1:2
        if u(i) >= 0.999, c = T.peligro; elseif u(i) > 0.85, c = T.aviso; else, c = T.ok; end
        set(A.b(i), 'XData', A.x0 + [0 u(i) u(i) 0]*A.w, 'FaceColor', c);
        if u(i) >= 0.999, s = 'SATURADO'; else, s = sprintf('%.0f %%', 100*u(i)); end
        set(A.t(i), 'String', s);
    end
end

function v = campoO(s, f, def)
    if isfield(s, f), v = s.(f); else, v = def; end
end
