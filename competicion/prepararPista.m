function pista = prepararPista(path, nSuav)
% PREPARARPISTA  Rumbo psi y curvatura kappa en cada punto de la pista (una sola vez).
%   pista = prepararPista(path, nSuav)
%   path: línea central cerrada (N x 2).  nSuav: puntos del suavizado (por defecto 5).
%   Devuelve pista.P, pista.psi, pista.kappa (>0 curva a la izquierda) y pista.ds.
% La pista es una poligonal y el rumbo salta en cada vértice (lo que le pasaba
% a Stanley). Por eso calculo la tangente en cada vértice con el punto anterior
% y el siguiente, saco kappa = dpsi/ds y la suavizo.

    if nargin < 2, nSuav = 5; end
    P = path;  N = size(P,1);
    ip = [2:N, 1]';          % índice siguiente (pista cerrada)
    im = [N, 1:N-1]';        % índice anterior

    % Longitud de cada segmento i -> i+1
    d  = P(ip,:) - P;
    ds = hypot(d(:,1), d(:,2));

    % Tangente en cada vértice por diferencia centrada
    dc  = P(ip,:) - P(im,:);
    psi = unwrap(atan2(dc(:,2), dc(:,1)));

    % Curvatura kappa = dpsi/ds (corrijo el salto de 2*pi al cerrar la vuelta)
    dpsi = psi(ip) - psi(im);
    dpsi = atan2(sin(dpsi), cos(dpsi));        % envuelve a [-pi, pi]
    kappa = dpsi ./ (ds + ds(im));             % ds(im)+ds = arco entre im e ip

    % Suavizado: media móvil circular (la pista es cerrada)
    if nSuav > 1
        h = floor(nSuav/2);
        kext  = [kappa(end-h+1:end); kappa; kappa(1:h)];
        kappa = conv(kext, ones(nSuav,1)/nSuav, 'valid');
    end

    pista.P = P;  pista.psi = psi;  pista.kappa = kappa;  pista.ds = ds;
end
