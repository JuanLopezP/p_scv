function animarE1(hist, p, ctrl, varargin)
% ANIMARE1  Animación de la prueba de aceleración y frenada (E1) a partir de simularE1.
%   animarE1(hist, p, ctrl)                -> mismas entradas que animarE1
%   Opciones ('nombre', valor):
%     'fantasma', true          coche de referencia "ideal" (verde translúcido), ver abajo
%     'camara', 'tv'            'tv' | 'lateral' | 'persecucion' | 'cenital'
%     'video', 'e1.mp4'         graba un vídeo (una pasada) y cierra la ventana
%     'fps', 30  'velocidad', 1  'foto', t  'fotoArchivo', 'x.png'  'resolucion', [1280 720]
%     'titulo', 'subtitulo', 'bucle'
%
%   Rojo = tu simulación (hist). Verde translúcido = referencia ideal calculada aquí (la misma
%   de animarE1): acelera a tope (Fx_drive_max limitado por agarre), mantiene ctrl.v_cru y
%   frena a tope de agarre justo a tiempo para parar en p.x_box, con las resistencias de
%   pasoDinamico. Es una referencia de diseño (opinión), no un resultado del profesor.
%   Los dos coches van en carriles distintos SOLO para verse; en la simulación Y = 0.
%   Suelo: cuadros = salida y meta (x_meta); línea naranja = orden de frenada (x_fren);
%   zona rojiza = caja de frenada hasta x_box (conos naranjas grandes al final).
%   Barras ACEL/FRENO = hist.Fx (salida del controlador, antes del recorte por agarre).
%   'leyenda', false quita el panel de leyenda (qué es cada color).
%   'hud', false oculta todos los paneles (imagen limpia, p. ej. para la portada).
%   Acepta también las llamadas de la versión anterior ('seguir', 'paso', argumentos
%   posicionales): ver animacion/av2_legado.m.
%   Solo MATLAB base (sin toolboxes).

    op = struct('fantasma', true, 'camara', 'tv', 'video', '', 'fps', 30, 'resolucion', [1280 720], ...
                'velocidad', 1, 'foto', [], 'fotoArchivo', 'E1_foto.png', ...
                'titulo', 'E1 · ACELERACIÓN Y FRENADA', 'subtitulo', '', 'bucle', false, ...
                'hud', true, 'leyenda', true, 'cerrarAlGrabar', true, 'oculta', false);
    addpath(fullfile(fileparts(mfilename('fullpath')), 'animacion'));   % funciones av2_*
    op = av2_opciones(op, av2_legado(varargin, {'paso','seguir','gif'}));
    T = av2_tema();
    if isempty(op.subtitulo)
        op.subtitulo = sprintf('PI de velocidad · v_{cru} = %g m/s · frena en %g m · caja hasta %g m', ...
                               ctrl.v_cru, ctrl.x_fren, p.x_box);
    end

    %% Datos
    dt = hist.t(2) - hist.t(1);
    D = av2_telemetria(hist, p);
    id = perfilIdeal(p, ctrl, dt);
    L = p.ld + p.lt;
    FxAg = p.mu_d*p.m*p.g*p.lt/L + p.mu_t*p.m*p.g*p.ld/L;          % mismo límite que pasoDinamico
    yR = -0.9*op.fantasma;  yI = 0.9;                                % carriles visuales
    tt = hist.t;
    if op.fantasma && id.t(end) > tt(end), tt = 0:dt:id.t(end); end
    t_meta = interp1([-1 hist.x], [0 hist.t], p.x_meta, 'linear', NaN);   % instante de cruce de meta

    %% Escena
    [fig, ax] = av2_escena('E1 · Aceleración v2', op.resolucion, op);
    Xmax = max([p.x_box, max(hist.x), id.x(end)]) + 25;
    W = 2.5;
    av2_cesped(ax, [-40 Xmax+60], [-50 50]);
    av2_cinta(ax, [-15 W+0.8; Xmax W+0.8], [-15 -W-0.8; Xmax -W-0.8], 0, T.asfalto);
    av2_cinta(ax, [p.x_meta W+0.8; p.x_box W+0.8], [p.x_meta -W-0.8; p.x_box -W-0.8], 0.003, [0.50 0.30 0.30]);
    xc = 0:5:p.x_box;
    av2_conos(ax, [xc' W*ones(numel(xc),1)], T.azul, 'peq');
    av2_conos(ax, [xc' -W*ones(numel(xc),1)], T.amarillo, 'peq');
    av2_conos(ax, [0 W+0.5; 0 -W-0.5; p.x_meta W+0.5; p.x_meta -W-0.5; ...
                   p.x_box W+0.5; p.x_box -W-0.5; p.x_box+1 0], T.naranja, 'grande');
    av2_lineaMeta(ax, [0 -W], [0 W], 0.6, 8);
    av2_lineaMeta(ax, [p.x_meta -W], [p.x_meta W], 0.6, 8);
    av2_cinta(ax, [ctrl.x_fren-0.15 W; ctrl.x_fren-0.15 -W], [ctrl.x_fren+0.15 W; ctrl.x_fren+0.15 -W], 0.006, T.naranja);
    for xm = 25:25:Xmax-20
        text(xm, -W-2.2, 1.0, sprintf(' %d m ', xm), 'Parent', ax, 'Color', [1 1 1], ...
             'BackgroundColor', [0.1 0.1 0.12], 'FontWeight', 'bold', 'HorizontalAlignment', 'center');
    end
    text(ctrl.x_fren, W+2.2, 1.0, ' FRENADA ', 'Parent', ax, 'Color', [0 0 0], 'BackgroundColor', T.naranja, ...
         'FontWeight', 'bold', 'HorizontalAlignment', 'center');
    text(p.x_box, W+2.2, 1.0, ' FIN DE CAJA ', 'Parent', ax, 'Color', [1 1 1], 'BackgroundColor', [0.7 0.05 0.05], ...
         'FontWeight', 'bold', 'HorizontalAlignment', 'center');
    set(ax, 'XLim', [-40 Xmax+60], 'YLim', [-50 50], 'ZLim', [-1 40]);
    E = av2_estela(ax, hist.x, yR*ones(size(hist.x)), hist.vx, [0 max(hist.vx)], 'velocidad', 0.3);
    car = av2_coche(ax, p, T.coche1);
    if op.fantasma, carI = av2_coche(ax, p, T.fantasma, 0.40); else, carI = []; end

    %% HUD
    S.cab = av2_cabecera(fig, op.titulo, op.subtitulo, [0.012 0.85 0.56 0.135]);
    vmax = 10*ceil(max([hist.vx id.v])*3.6*1.15/10);
    S.dri = av2_hudConduccion(fig, [0.012 0.02 0.34 0.25], vmax, 0.5);
    S.pro = progreso(fig, [0.70 0.80 0.288 0.185], p, ctrl, Xmax - 25, op.fantasma);
    cols = [T.coche1; T.fantasma];  nS = 1 + op.fantasma;
    Xs = {hist.x, id.x};  Vs = {hist.vx*3.6, id.v*3.6};
    refV = struct('y', ctrl.v_cru*3.6, 'color', [0.7 0.7 0.7], 'txt', 'v_{cru}', 'estilo', ':');
    S.sv = av2_serie(fig, [0.70 0.43 0.288 0.355], 'VELOCIDAD vs POSICIÓN', 'v [km/h]', ...
                     Xs(1:nS), Vs(1:nS), cols(1:nS,:), refV, 'x [m]');
    refF = struct('y', {p.Fx_drive_max, -min(p.Fx_brake_max, FxAg), FxAg}, ...
                  'color', {T.ok, T.peligro, [0.8 0.8 0.8]}, 'txt', {'motor', 'freno', 'agarre'}, ...
                  'estilo', {':', ':', '--'});
    Ts = {hist.t, id.t};  Fs = {hist.Fx, id.Fx};
    S.sf = av2_serie(fig, [0.70 0.02 0.288 0.395], 'FUERZA LONGITUDINAL', 'F_x [N]', Ts(1:nS), Fs(1:nS), cols(1:nS,:), refF);
    if op.leyenda
        it = {T.coche1, 'tu simulación (hist)', 'coche'};
        if op.fantasma, it = [it; {T.fantasma, 'referencia ideal (cálculo propio)', 'fantasma'}]; end
        it = [it; {[], 'estela: velocidad (azul lento, rojo rápido)', 'velocidad'}; ...
              {T.naranja, 'orden de frenada (x_{fren})', 'linea'}; {[0.55 0.30 0.30], 'caja de frenada (hasta x_{box})', 'coche'}];
        av2_leyenda(fig, it);
    end
    S.avi = av2_aviso(fig);

    S.ax = ax;  S.op = op;  S.h = hist;  S.D = D;  S.id = id;  S.car = car;  S.carI = carI;  S.E = E;
    S.yR = yR;  S.yI = yI;  S.p = p;  S.ctrl = ctrl;  S.t_meta = t_meta;  S.cam = [];  S.kprev = [1 1];
    S.dt = dt;  S.escena.centro = [p.x_box/2 0];  S.escena.radio = p.x_box*0.6;
    av2_reproducir(fig, tt, S, @dibujar, op);
end

%% ---------------------------------------------------------------------------------------------
function S = dibujar(S, k, dtSim)
    h = S.h;  D = S.D;  id = S.id;  p = S.p;  T = av2_tema();
    kr = min(k, numel(h.t));  ki = min(k, numel(id.t));
    X = h.x(kr);  t = (k-1)*S.dt;
    frenando = h.Fx(kr) < 0;  parado = kr == numel(h.t);
    S.car = av2_moverCoche(S.car, X, S.yR, 0, 0, X - h.x(S.kprev(1)), frenando, ...
                           av2_colorAssi(ternario(parado, 'fin', 'conduciendo'), t));
    if ~isempty(S.carI)
        S.carI = av2_moverCoche(S.carI, id.x(ki), S.yI, 0, 0, id.x(ki) - id.x(S.kprev(2)), id.Fx(ki) < 0, []);
    end
    S.kprev = [kr ki];
    av2_actEstela(S.E, kr);
    av2_actConduccion(S.dri, h.vx(kr)*3.6, D.acel(kr), D.freno(kr), 0);
    av2_actSerie(S.sv, [kr ki]);  av2_actSerie(S.sf, [kr ki]);
    actProgreso(S.pro, X, id.x(ki));
    if parado, fase = 'PARADO'; elseif frenando, fase = 'FRENANDO'; elseif h.vx(kr) < 0.98*S.ctrl.v_cru, fase = 'ACELERANDO';
    else, fase = 'CRUCERO'; end
    leyenda = '';
    if ~isempty(S.carI)
        leyenda = sprintf('   \\color[rgb]{%.2f %.2f %.2f}\\bullet tu simulación  \\color[rgb]{%.2f %.2f %.2f}\\bullet ideal', T.coche1, T.fantasma);
    end
    av2_actCabecera(S.cab, t, sprintf('%s · x = %.1f m · F_x = %+.0f N%s', fase, X, h.Fx(kr), leyenda));
    if parado
        if X <= p.x_box
            av2_actAviso(S.avi, sprintf('PARADO EN %.1f m  ·  OK (caja hasta %g m)', X, p.x_box), [0.05 0.45 0.15]);
        else
            av2_actAviso(S.avi, sprintf('FUERA DE CAJA: +%.1f m', X - p.x_box), [0.75 0.05 0.05]);
        end
    elseif isfinite(S.t_meta) && t >= S.t_meta && t < S.t_meta + 2.5
        av2_actAviso(S.avi, sprintf('META %g m  ·  %.2f s', p.x_meta, S.t_meta), [0.05 0.30 0.60]);
    elseif X > p.x_box
        av2_actAviso(S.avi, sprintf('FUERA DE CAJA: +%.1f m', X - p.x_box), [0.75 0.05 0.05]);
    else
        av2_actAviso(S.avi, '');
    end
    S.cam = av2_camara(S.ax, S.op.camara, X, 0, 0, S.cam, dtSim, S.escena);
end

function P = progreso(fig, pos, p, ctrl, xmax, fantasma)
% Barra horizontal 0..xmax con salida, meta, frenada y fin de caja, y la posición de los coches.
    T = av2_tema();
    [ax, ar] = av2_panel(fig, pos, 'POSICIÓN EN LA RECTA');
    x0 = 0.12;  x1 = ar - 0.12;  f = @(x) x0 + (x1 - x0)*x/xmax;
    yb = 0.42;
    patch('Parent', ax, 'XData', [x0 x1 x1 x0], 'YData', yb + [-0.04 -0.04 0.04 0.04], 'FaceColor', [0.25 0.26 0.29], 'EdgeColor', 'none');
    patch('Parent', ax, 'XData', [f(p.x_meta) f(p.x_box) f(p.x_box) f(p.x_meta)], 'YData', yb + [-0.04 -0.04 0.04 0.04], ...
          'FaceColor', [0.55 0.20 0.20], 'EdgeColor', 'none');
    marcas = {0, 'salida', [1 1 1]; p.x_meta, sprintf('%g', p.x_meta), [1 1 1]; ...
              ctrl.x_fren, 'fren.', T.naranja; p.x_box, sprintf('%g m', p.x_box), T.peligro};
    for i = 1:size(marcas,1)
        plot(ax, f(marcas{i,1})*[1 1], yb + [-0.10 0.10], '-', 'Color', marcas{i,3}, 'LineWidth', 1.5);
        av2_texto(ax, f(marcas{i,1}), yb - 0.17, marcas{i,2}, 0.10, marcas{i,3}, 'HorizontalAlignment', 'center');
    end
    P.f = f;  P.yb = yb;
    P.r = plot(ax, NaN, NaN, 'v', 'MarkerSize', 11, 'MarkerFaceColor', T.coche1, 'MarkerEdgeColor', [1 1 1]);
    if fantasma
        P.i = plot(ax, NaN, NaN, '^', 'MarkerSize', 9, 'MarkerFaceColor', T.fantasma, 'MarkerEdgeColor', [1 1 1]);
    else, P.i = []; end
    P.txt = av2_texto(ax, ar - 0.06, 0.80, '', 0.12, T.texto, 'HorizontalAlignment', 'right');
end

function actProgreso(P, xr, xi)
    set(P.r, 'XData', P.f(xr), 'YData', P.yb + 0.12);
    if ~isempty(P.i), set(P.i, 'XData', P.f(xi), 'YData', P.yb - 0.12);
        set(P.txt, 'String', sprintf('ventaja ideal: %+.1f m', xi - xr));
    end
end

function id = perfilIdeal(p, ctrl, dt)
% Referencia ideal (copiada de animarE1): acelera a tope, crucero a v_cru y frena a tope de
% agarre justo a tiempo para parar en x_box. Misma física longitudinal que pasoDinamico.
    L = p.ld + p.lt;
    FxAg = p.mu_d*p.m*p.g*p.lt/L + p.mu_t*p.m*p.g*p.ld/L;
    Fmot = min(p.Fx_drive_max, FxAg);  Ffre = min(p.Fx_brake_max, FxAg);
    Rr = p.fr*p.m*p.g*cos(p.theta);
    aFre = (Ffre + Rr)/p.m;                 % deceleración garantizada (sin contar el aero)
    x = 0; v = 0; t = 0; frenando = false;
    N = round(60/dt);  id.t = zeros(1,N); id.x = id.t; id.v = id.t; id.Fx = id.t;
    for k = 1:N
        Ra = 0.5*p.rho*p.Cd*p.Af*v^2;
        if ~frenando && v^2/(2*aFre) >= p.x_box - x, frenando = true; end
        if frenando,                 F = -Ffre;
        elseif v < ctrl.v_cru,       F = Fmot;
        else,                        F = Ra + Rr;          % mantener crucero
        end
        a = (F - Ra - (v > 0)*Rr)/p.m;
        id.t(k) = t; id.x(k) = x; id.v(k) = v; id.Fx(k) = F;
        x = x + v*dt;  v = max(v + a*dt, 0);  t = t + dt;
        if frenando && v <= 0.05, break; end
    end
    f = 1:k;  id.t = id.t(f); id.x = id.x(f); id.v = id.v(f); id.Fx = id.Fx(f);
end

function out = ternario(c, a, b)
    if c, out = a; else, out = b; end
end
