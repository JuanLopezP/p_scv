function h = av2_conos(ax, P, color, tipo)
% AV2_CONOS  Dibuja conos FS en los puntos P (n x 2) como UN solo patch (rápido).
%   tipo = 'peq'    -> cono pequeño (228 x 228 x 325 mm, reglamento FS), franja blanca
%                      (negra si el cono es amarillo)
%   tipo = 'grande' -> cono naranja grande (285 x 285 x 505 mm), dos franjas blancas
%   Medidas tomadas del reglamento FS (Competition Handbook, apartado de conos);
%   compruébalo si lo citas. El color es el que le pases (azul/amarillo/naranja).
    if nargin < 4, tipo = 'peq'; end
    n = 8;  th = linspace(0, 2*pi, n+1)';  th(end) = [];  th = th + pi/8;
    if strcmp(tipo, 'grande')
        H = 0.505;  rb = 0.125;  rt = 0.025;  lb = 0.285/2;
        bandas = [0 0.20 0; 0.20 0.27 1; 0.27 0.34 0; 0.34 0.40 1; 0.40 1 0];
    else
        H = 0.325;  rb = 0.10;  rt = 0.02;  lb = 0.228/2;
        bandas = [0 0.40 0; 0.40 0.62 1; 0.62 1 0];
    end
    if color(1) > 0.8 && color(2) > 0.6 && color(3) < 0.4, franja = [0.05 0.05 0.05];
    else, franja = [0.97 0.97 0.97]; end
    zb = 0.02;                                  % grosor de la base
    % plantilla de un cono
    Vt = [-lb -lb 0; lb -lb 0; lb lb 0; -lb lb 0; -lb -lb zb; lb -lb zb; lb lb zb; -lb lb zb];
    Ft = [5 6 7 8 NaN; 1 2 6 5 NaN; 2 3 7 6 NaN; 3 4 8 7 NaN; 4 1 5 8 NaN];
    Ct = repmat(color*0.85, 5, 1);
    for b = 1:size(bandas,1)
        z1 = zb + bandas(b,1)*(H-zb);  z2 = zb + bandas(b,2)*(H-zb);
        r1 = rb + (rt-rb)*bandas(b,1);  r2 = rb + (rt-rb)*bandas(b,2);
        base = size(Vt,1);
        Vt = [Vt; r1*cos(th) r1*sin(th) z1*ones(n,1); r2*cos(th) r2*sin(th) z2*ones(n,1)]; %#ok<AGROW>
        for j = 1:n
            j2 = mod(j,n) + 1;
            Ft(end+1,:) = [base+j base+j2 base+n+j2 base+n+j NaN]; %#ok<AGROW>
            if bandas(b,3), Ct(end+1,:) = franja; else, Ct(end+1,:) = color; end %#ok<AGROW>
        end
    end
    nv = size(Vt,1);  nf = size(Ft,1);  m = size(P,1);
    V = zeros(nv*m, 3);  F = zeros(nf*m, 5);  C = zeros(nf*m, 3);
    for i = 1:m
        V((i-1)*nv+(1:nv),:) = Vt + [P(i,1) P(i,2) 0];
        F((i-1)*nf+(1:nf),:) = Ft + (i-1)*nv;
        C((i-1)*nf+(1:nf),:) = Ct;
    end
    h = patch('Parent', ax, 'Vertices', V, 'Faces', av2_rellenarCaras(F), 'FaceVertexCData', C, 'FaceColor', 'flat', ...
              'EdgeColor', 'none', 'FaceLighting', 'flat', 'AmbientStrength', 0.6, ...
              'HandleVisibility', 'off');
end
