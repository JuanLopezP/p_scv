function mapa = mapaVuelta(Xh, Yh, N, nArm, inicio)
% MAPAVUELTA  Mapa de la pista a partir de la trayectoria ESTIMADA de la vuelta de reconocimiento.
%   mapa = mapaVuelta(Xh, Yh, N, nArm, inicio)
%   Xh, Yh : posición estimada por el EKF durante la vuelta 1
%   N      : puntos del mapa (uso los mismos que la línea central)
%   nArm   : armónicos que conservo del filtro de Fourier (quita el ruido del EKF)
%   inicio : [X Y] de la salida; el mapa empieza en el punto más cercano a ella
% Es "teach and repeat": el mapa es por donde pasó el coche, no la línea central real.
% Arrastra el error del EKF y el error de seguimiento de la vuelta 1.
    Xh = Xh(:);  Yh = Yh(:);
    % 1) Distancia recorrida y remuestreo a N puntos equiespaciados (vuelta cerrada)
    ds = hypot(diff(Xh), diff(Yh));
    s  = [0; cumsum(ds)];
    [s, iu] = unique(s);  Xh = Xh(iu);  Yh = Yh(iu);
    sN = linspace(0, s(end), N+1)';  sN(end) = [];
    P  = [interp1(s, Xh, sN), interp1(s, Yh, sN)];
    % 2) Filtro paso bajo: la vuelta es cerrada, así que X(s) e Y(s) son periódicas y las
    %    puedo escribir como serie de Fourier. Me quedo con los nArm primeros armónicos.
    %    Probé antes una media móvil: con poca ventana deja ruido en kappa y con mucha
    %    recorta las curvas (el mapa se mete hacia dentro). Fourier quita el ruido sin ese sesgo.
    F = fft(P);
    F(nArm+2:end-nArm, :) = 0;          % fuera los armónicos altos (positivos y negativos)
    P = real(ifft(F));
    % 3) Que empiece en la salida (el detector de vuelta y el PP empiezan en el punto 1)
    [~, i0] = min((P(:,1)-inicio(1)).^2 + (P(:,2)-inicio(2)).^2);
    mapa = circshift(P, -(i0-1), 1);
end
