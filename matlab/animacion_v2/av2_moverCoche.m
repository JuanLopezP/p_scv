function car = av2_moverCoche(car, X, Y, psi, delta, ds, freno, colorAssi)
% AV2_MOVERCOCHE  Coloca el coche creado con av2_coche en (X, Y, psi).
%   car = av2_moverCoche(car, X, Y, psi, delta, ds, freno, colorAssi)
%   delta     ángulo de las ruedas delanteras [rad] (0 si no se conoce)
%   ds        distancia recorrida desde el último fotograma [m] (hace girar las ruedas)
%   freno     true -> luz de freno encendida
%   colorAssi [r g b] de las luces ASSI, o [] para dejarlas apagadas
%   Las ruedas giran ds/R, pero el giro visible por fotograma se limita a 0.45 rad para que
%   no aparezca el efecto estroboscópico (rueda que "gira hacia atrás"). Es solo estético.

    if nargin < 6 || isempty(ds), ds = 0; end
    if nargin < 7 || isempty(freno), freno = false; end
    if nargin < 8, colorAssi = []; end

    dphi = ds / car.Rw;
    dphi = sign(dphi) * min(abs(dphi), 0.45);
    car.phi = mod(car.phi + dphi, 2*pi);
    cphi = cos(car.phi);  sphi = sin(car.phi);

    V = zeros(car.nV, 3);
    nB = size(car.Vbody,1);
    V(1:nB,:) = car.Vbody;
    for w = 1:4
        Vw = car.Vrueda{w};
        % giro de rodadura alrededor de y
        x1 = Vw(:,1)*cphi + Vw(:,3)*sphi;
        z1 = -Vw(:,1)*sphi + Vw(:,3)*cphi;
        y1 = Vw(:,2);
        % dirección (solo delanteras)
        if car.delantera(w) && delta ~= 0
            cd = cos(delta);  sd = sin(delta);
            x2 = x1*cd - y1*sd;  y2 = x1*sd + y1*cd;
        else
            x2 = x1;  y2 = y1;
        end
        V(car.idxRueda{w},:) = [x2 + car.hub(w,1), y2 + car.hub(w,2), z1 + car.Rw];
    end

    c = cos(psi);  s = sin(psi);
    Vg = [X + c*V(:,1) - s*V(:,2), Y + s*V(:,1) + c*V(:,2), V(:,3)];
    C = car.Cbase;
    if freno, C(car.idxFreno,:) = repmat([1 0.12 0.10], numel(car.idxFreno), 1); end
    if ~isempty(colorAssi), C(car.idxAssi,:) = repmat(colorAssi, numel(car.idxAssi), 1); end
    set(car.h, 'Vertices', Vg, 'FaceVertexCData', C);

    Vs = car.Vsombra;
    set(car.hs, 'Vertices', [X + c*Vs(:,1) - s*Vs(:,2), Y + s*Vs(:,1) + c*Vs(:,2), 0.012*ones(4,1)]);
end
