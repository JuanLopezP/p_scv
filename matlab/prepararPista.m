function pista = prepararPista(path, nSuav)
% PREPARARPISTA  Precalcula, UNA sola vez por pista, el rumbo de referencia
% psi_ref y la curvatura kappa en cada punto de la línea central.
%
%   pista = prepararPista(path, nSuav)
%
%   path  : N x 2, puntos [X Y] de la línea central (pista CERRADA, como
%           la de generarPista). Recorrida en el sentido de avance.
%   nSuav : nº de puntos de la media móvil para suavizar kappa (impar; 1 = sin
%           suavizar). Por defecto 5.
%
%   pista.P     : N x 2, los mismos puntos
%   pista.psi   : N x 1, rumbo de la tangente en cada punto [rad] (sin saltos
%                 de 2*pi: "unwrap")
%   pista.kappa : N x 1, curvatura con signo [1/m] (>0 = curva a la IZQUIERDA)
%   pista.ds    : N x 1, longitud de cada segmento i -> i+1 [m]
%
% POR QUÉ HACE FALTA:
%  - El LQR necesita kappa en dos sitios: en el estado (de_psi = r - vx*kappa)
%    y en la prealimentación delta_ff (volante que "pide" la curva).
%  - La pista es una POLIGONAL: el rumbo de cada segmento salta al pasar al
%    siguiente (lo viste en el diagnóstico de Stanley, docs/04a §3). Derivar esos
%    saltos da una kappa ruidosa. Aquí la tangente se calcula en cada VÉRTICE
%    con diferencias centradas (punto anterior y siguiente) y después se suaviza.
%
% FÓRMULA:  kappa = d(psi)/ds  (variación del rumbo por metro recorrido).
%           En una circunferencia de radio R, kappa = 1/R.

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

    % Curvatura: d(psi)/ds con diferencia centrada. Al cerrar la vuelta psi
    % ha girado 2*pi, así que se corrige el salto entre el último y el primero.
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
