function car = av2_coche(ax, p, color, alfa)
% AV2_COCHE  Crea un monoplaza Formula Student Driverless 3D en los ejes ax.
%   car = av2_coche(ax, p, color)          -> coche opaco del color dado
%   car = av2_coche(ax, p, color, 0.35)    -> coche translúcido (fantasma / estimado)
%
%   Geometría en ejes del vehículo: origen en el CG, x hacia delante, y a la izquierda, z arriba.
%   Usa p.ld y p.lt para colocar los ejes: la batalla del dibujo es la del modelo. El resto de
%   medidas (vía, ruedas, alerones, LiDAR...) son SOLO visuales, no parámetros de la planta.
%   Se mueve con av2_moverCoche. No usa hgtransform: recalcula vértices (funciona en Octave).
%
%   Piezas: monocasco, pontones, arco antivuelco con luces ASSI, cámara sobre el arco,
%   LiDAR en el morro, alerones delantero y trasero, luz de freno ("rain light") y 4 ruedas
%   con llanta de radios (se ve el giro). Ruedas delanteras orientables con delta.

    if nargin < 4 || isempty(alfa), alfa = 1; end
    T = av2_tema();
    ld = p.ld;  lt = p.lt;
    car.Rw = 0.25;  Ww = 0.20;  via = 1.22;        % radio y ancho de rueda, vía (visuales)
    oscuro = 0.55*color;

    G = struct('V', zeros(0,3), 'F', zeros(0,8), 'C', zeros(0,3));

    %% Monocasco (loft de secciones octogonales): [x, semiancho, z_abajo, z_arriba]
    sec = [ ld+1.00, 0.07, 0.12, 0.20;
            ld+0.55, 0.17, 0.08, 0.34;
            ld-0.10, 0.27, 0.06, 0.46;
            -0.25,   0.33, 0.06, 0.52;
            -lt+0.10,0.30, 0.08, 0.50;
            -lt-0.35,0.18, 0.12, 0.36 ];
    P = cell(size(sec,1),1);
    for i = 1:size(sec,1), P{i} = seccionOct(sec(i,1), sec(i,2), sec(i,3), sec(i,4)); end
    % colores por cara del octógono: 1 = suelo (carbono), resto = carrocería
    colCaras = [T.carbono; oscuro; color; color; color; color; color; oscuro];
    G = loft(G, P, colCaras, true);

    %% Pontones
    for s = [-1 1]
        Pp = {rectYZ(ld-0.15, s*[0.27 0.50], [0.10 0.30]), rectYZ(-lt+0.30, s*[0.28 0.56], [0.10 0.42])};
        G = loft(G, Pp, [T.carbono; color; color; oscuro], true);
    end

    %% Habitáculo (sin piloto: es driverless) y arco antivuelco con luces ASSI
    G = caja(G, [-0.55 0.30], [-0.21 0.21], [0.525 0.535], [0.03 0.03 0.03]);
    xa = -0.62;
    G = caja(G, [xa-0.03 xa+0.03], [ 0.20 0.25], [0.45 0.98], T.carbono);
    G = caja(G, [xa-0.03 xa+0.03], [-0.25 -0.20], [0.45 0.98], T.carbono);
    G = caja(G, [xa-0.03 xa+0.03], [-0.25 0.25], [0.95 1.00], T.carbono);
    nA = size(G.F,1);
    G = caja(G, [xa-0.05 xa+0.05], [ 0.26 0.34], [0.86 0.96], [0.3 0.3 0.3]);   % ASSI izq
    G = caja(G, [xa-0.05 xa+0.05], [-0.34 -0.26], [0.86 0.96], [0.3 0.3 0.3]);  % ASSI der
    car.idxAssi = (nA+1):size(G.F,1);
    G = caja(G, [xa-0.02 xa+0.12], [-0.07 0.07], [1.00 1.08], [0.05 0.05 0.05]); % cámara
    G = cilindro(G, [ld+0.92 0 0.26], 0.07, 0.09, 10, [0.08 0.08 0.08]);          % LiDAR

    %% Alerón delantero
    G = caja(G, [ld+0.50 ld+0.98], [-0.72 0.72], [0.05 0.08], T.carbono);
    G = caja(G, [ld+0.55 ld+0.80], [-0.72 -0.30], [0.11 0.135], color);
    G = caja(G, [ld+0.55 ld+0.80], [ 0.30  0.72], [0.11 0.135], color);
    for s = [-1 1]
        G = caja(G, [ld+0.45 ld+1.00], s*[0.72 0.74], [0.03 0.24], T.carbono);
    end

    %% Alerón trasero (planos + derivas + soportes)
    xr = -lt;
    G = caja(G, [xr-0.70 xr-0.30], [-0.50 0.50], [0.80 0.84], T.carbono);
    G = caja(G, [xr-0.42 xr-0.22], [-0.50 0.50], [0.90 0.95], color);
    for s = [-1 1]
        G = caja(G, [xr-0.75 xr-0.18], s*[0.50 0.52], [0.55 1.02], color);
        G = caja(G, [xr-0.45 xr-0.40], s*[0.12 0.15], [0.35 0.80], T.carbono);
    end

    %% Luz de freno (rain light), detrás del difusor
    nL = size(G.F,1);
    G = caja(G, [xr-0.50 xr-0.46], [-0.07 0.07], [0.40 0.47], [0.35 0.05 0.05]);
    car.idxFreno = (nL+1):size(G.F,1);

    car.Vbody = G.V;  nB = size(G.V,1);
    Fall = G.F;  Call = G.C;

    %% Ruedas
    hubs = [ ld,  via/2;  ld, -via/2;  -lt,  via/2;  -lt, -via/2 ];
    car.hub = hubs;  car.delantera = [true true false false];
    car.Vrueda = cell(1,4);  car.idxRueda = cell(1,4);
    off = nB;
    for w = 1:4
        lado = sign(hubs(w,2));
        [Vw, Fw, Cw] = rueda(car.Rw, Ww, 16, lado);
        car.Vrueda{w} = Vw;
        car.idxRueda{w} = off + (1:size(Vw,1));
        Fw(~isnan(Fw)) = Fw(~isnan(Fw)) + off;
        Fall = [Fall; Fw];  Call = [Call; Cw];   %#ok<AGROW>
        off = off + size(Vw,1);
    end
    car.nV = off;
    car.Cbase = Call;

    V0 = zeros(off,3);  V0(1:nB,:) = car.Vbody;
    car.h = patch('Parent', ax, 'Vertices', V0, 'Faces', av2_rellenarCaras(Fall), 'FaceVertexCData', Call, ...
                  'FaceColor', 'flat', 'EdgeColor', 'none', 'FaceAlpha', alfa, ...
                  'FaceLighting', 'flat', 'AmbientStrength', 0.55, 'DiffuseStrength', 0.6, ...
                  'SpecularStrength', 0.25, 'HandleVisibility', 'off');
    % Sombra (rectángulo oscuro translúcido en el suelo)
    car.Vsombra = [ld+1.0 0.75 0; -lt-0.75 0.75 0; -lt-0.75 -0.75 0; ld+1.0 -0.75 0];
    car.hs = patch('Parent', ax, 'Vertices', car.Vsombra, 'Faces', 1:4, 'FaceColor', [0 0 0], ...
                   'EdgeColor', 'none', 'FaceAlpha', 0.28*alfa, 'FaceLighting', 'none', ...
                   'HandleVisibility', 'off');
    car.phi = 0;            % ángulo de giro de las ruedas (visual)
    car.alfa = alfa;
end

%% ------------------------------------------------------------------ piezas
function P = seccionOct(x, hw, zb, zt)
    h = zt - zb;
    yz = [-0.70*hw zb; 0.70*hw zb; hw zb+0.30*h; hw zb+0.70*h; ...
           0.55*hw zt; -0.55*hw zt; -hw zb+0.70*h; -hw zb+0.30*h];
    P = [x*ones(8,1) yz];
end

function P = rectYZ(x, ys, zs)
    ys = sort(ys);
    P = [x ys(1) zs(1); x ys(2) zs(1); x ys(2) zs(2); x ys(1) zs(2)];
end

function G = loft(G, P, colCaras, tapas)
% Une secciones consecutivas (mismo nº de puntos) con quads. colCaras: color por arista.
    n = size(P{1},1);
    for i = 1:numel(P)-1
        base = size(G.V,1);
        G.V = [G.V; P{i}; P{i+1}];
        for j = 1:n
            j2 = mod(j, n) + 1;
            G.F(end+1,:) = [base+j, base+j2, base+n+j2, base+n+j, NaN(1,4)];
            G.C(end+1,:) = colCaras(min(j, size(colCaras,1)),:);
        end
    end
    if tapas
        for i = [1 numel(P)]
            base = size(G.V,1);
            G.V = [G.V; P{i}];
            f = NaN(1,8);  f(1:n) = base + (1:n);
            G.F(end+1,:) = f;  G.C(end+1,:) = colCaras(end,:);
        end
    end
end

function G = caja(G, xs, ys, zs, col)
    xs = sort(xs);  ys = sort(ys);  zs = sort(zs);
    base = size(G.V,1);
    [Xc, Yc, Zc] = ndgrid(xs, ys, zs);
    G.V = [G.V; Xc(:) Yc(:) Zc(:)];
    F = [1 2 4 3; 5 6 8 7; 1 2 6 5; 3 4 8 7; 1 3 7 5; 2 4 8 6] + base;
    G.F = [G.F; F NaN(6,4)];
    G.C = [G.C; repmat(col, 6, 1)];
end

function G = cilindro(G, c, r, h, n, col)
    th = linspace(0, 2*pi, n+1)';  th(end) = [];
    base = size(G.V,1);
    G.V = [G.V; c(1)+r*cos(th) c(2)+r*sin(th) c(3)*ones(n,1); ...
                c(1)+r*cos(th) c(2)+r*sin(th) (c(3)+h)*ones(n,1)];
    for j = 1:n
        j2 = mod(j,n) + 1;
        G.F(end+1,:) = [base+j base+j2 base+n+j2 base+n+j NaN(1,4)];
        G.C(end+1,:) = col;
    end
    f = NaN(1,8);  idx = base + n + (1:min(n,8));   % tapa superior (8 puntos bastan a esta escala)
    f(1:numel(idx)) = idx;
    G.F(end+1,:) = f;  G.C(end+1,:) = col;
end

function [V, F, C] = rueda(R, W, n, lado)
% Rueda en ejes de la rueda (centro en el buje, eje de giro = y). lado = +1 izq, -1 der.
% Neumático negro + llanta con radios alternos (para que se vea girar).
    th = linspace(0, 2*pi, n+1)';  th(end) = [];
    Rl = 0.66*R;                                   % radio de la llanta
    yo = lado*W/2;  yi = -lado*W/2;                % cara exterior / interior
    V = [R*cos(th)  yo*ones(n,1) R*sin(th);        % 1..n      borde exterior
         R*cos(th)  yi*ones(n,1) R*sin(th);        % n+1..2n   borde interior
         Rl*cos(th) yo*ones(n,1) Rl*sin(th);       % 2n+1..3n  llanta exterior
         0 yo+lado*0.01 0;                         % 3n+1      centro exterior
         0 yi 0];                                  % 3n+2      centro interior
    F = NaN(0,8);  C = zeros(0,3);
    neg = [0.07 0.07 0.07];  flanco = [0.13 0.13 0.14];
    for j = 1:n
        j2 = mod(j,n) + 1;
        F(end+1,:) = [j j2 n+j2 n+j NaN(1,4)];              C(end+1,:) = neg;      %#ok<AGROW> banda
        F(end+1,:) = [j j2 2*n+j2 2*n+j NaN(1,4)];          C(end+1,:) = flanco;   %#ok<AGROW> flanco
        if mod(j,2), cl = [0.78 0.79 0.82]; else, cl = [0.22 0.22 0.24]; end
        F(end+1,:) = [2*n+j 2*n+j2 3*n+1 NaN(1,5)];         C(end+1,:) = cl;       %#ok<AGROW> radio
        F(end+1,:) = [n+j n+j2 3*n+2 NaN(1,5)];             C(end+1,:) = neg;      %#ok<AGROW> interior
    end
end
