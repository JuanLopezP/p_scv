function D = av2_telemetria(h, p)
% AV2_TELEMETRIA  Magnitudes derivadas que usan las animaciones (a partir de un 'hist').
%   Toma lo que haya registrado y estima lo que falte, diciendo de dónde sale cada cosa:
%   r      : hist.r si existe; si no, derivada numérica de psi
%   delta  : hist.delta si existe; si no, de hist.af (E2, exacto: delta = af + (vy+ld r)/vx);
%            si no, estimación cinemática delta ~ atan(L r / vx) (aprox., ignora la deriva)
%   a_x    : derivada numérica de vx (suavizada 0.1 s); a_y = vx*r (exacta solo en estacionario)
%   Fx     : hist.Fx si existe (salida del controlador, ANTES de que la planta la recorte al
%            agarre); si no, se estima invirtiendo la longitudinal de pasoDinamico:
%            Fx ~ m a_x + F_aero + F_rodadura
    t = h.t(:)';  dt = t(2) - t(1);  n = numel(t);
    vx = h.vx(:)';
    D.t = t;  D.vx = vx;
    if isfield(h, 'psi'), psi = unwrap(h.psi(:)'); else, psi = zeros(1, n); end
    D.psi = psi;
    w = max(1, round(0.1/dt));
    if isfield(h, 'r'), D.r = h.r(:)';
    else, D.r = suave(gradient(psi, dt), w); end
    L = p.ld + p.lt;
    if isfield(h, 'delta')
        D.delta = h.delta(:)';  D.fuenteDelta = 'registrada';
    elseif isfield(h, 'af') && isfield(h, 'vy')
        D.delta = h.af(:)' + (h.vy(:)' + p.ld*D.r)./max(vx, 1);  D.fuenteDelta = 'exacta (de \alpha_f)';
    else
        D.delta = atan(L*D.r./max(vx, 1));  D.fuenteDelta = 'estimada (cinemática)';
    end
    D.ax = suave(gradient(vx, dt), w);
    D.ay = vx .* D.r;
    Ra = 0.5*p.rho*p.Cd*p.Af*vx.^2;  Rr = p.fr*p.m*p.g*cos(p.theta)*(vx > 0.05);
    if isfield(h, 'Fx'), D.Fx = h.Fx(:)';  D.fuenteFx = 'registrada';
    else, D.Fx = p.m*D.ax + Ra + Rr;  D.fuenteFx = 'estimada'; end
    % reparto motor/freno en [0 1] para las barras del HUD
    D.acel  = max(D.Fx, 0) / p.Fx_drive_max;
    D.freno = max(-D.Fx, 0) / p.Fx_brake_max;
    if isfield(h, 'X'), X = h.X(:)'; Y = h.Y(:)';
    elseif isfield(h, 'x'), X = h.x(:)'; Y = zeros(1, n);
    else, X = h.Xe(:)'; Y = zeros(1, n); end
    D.s = [0 cumsum(hypot(diff(X), diff(Y)))];
end

function y = suave(x, w)
    if w <= 1, y = x; return; end
    k = ones(1, w)/w;
    y = conv(x, k, 'same');
    m = floor(w/2);                       % bordes: sin el sesgo hacia cero de conv
    y(1:m) = x(1:m);  y(end-m+1:end) = x(end-m+1:end);
end
