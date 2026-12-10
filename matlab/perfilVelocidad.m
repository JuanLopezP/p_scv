function perfil = perfilVelocidad(centro, p)
% PERFILVELOCIDAD  Velocidad objetivo en cada punto de la pista.
%   perfil = perfilVelocidad(centro, p)
% Se calcula una sola vez antes de correr, porque la pista se conoce.
% Lo hago en tres pasos:
%   1) Límite de curva: v = sqrt(eta*mu*g/|kappa|). Sale de a_y = v^2*kappa <= mu*g.
%      eta < 1 deja margen al control lateral. En recta lo corto en v_max.
%   2) Pasada hacia atrás: frenar a tiempo antes de cada curva (a_fren).
%   3) Pasada hacia delante: no pedir más aceleración de la que da el motor.
% Ajustes en p.perfil (eta, v_max, a_fren, nSuav). Si no están, uso los de abajo.

    % Ajustes por defecto
    o.eta    = 0.85;   % parte del agarre lateral que uso en curva
    o.v_max  = 16;     % tope en recta [m/s]
    o.a_fren = 6;      % frenada que planifico [m/s^2]. Menos que el máximo (~14) porque el PI tarda en seguir
    o.nSuav  = 5;      % suavizado de kappa, igual que en LQR y MPC
    if isfield(p, 'perfil')
        c = fieldnames(p.perfil);
        for k = 1:numel(c), o.(c{k}) = p.perfil.(c{k}); end
    end

    % Curvatura y distancia recorrida (con prepararPista)
    pista = prepararPista(centro, o.nSuav);
    ds = pista.ds;
    N  = numel(ds);
    s  = [0; cumsum(ds(1:end-1))];

    % 1) Límite de curva
    v_curva = sqrt(o.eta * p.mu_d * p.g ./ max(abs(pista.kappa), 1e-6));
    v_curva = min(v_curva, o.v_max);

    % La pista es cerrada: hago las pasadas sobre 3 vueltas y me quedo con la del medio
    v  = [v_curva; v_curva; v_curva];
    d3 = [ds; ds; ds];
    M  = numel(v);

    % 2) Hacia atrás: v(i)^2 <= v(i+1)^2 + 2*a_fren*ds
    for i = M-1:-1:1
        v(i) = min(v(i), sqrt(v(i+1)^2 + 2*o.a_fren*d3(i)));
    end

    % 3) Hacia delante: v(i+1)^2 <= v(i)^2 + 2*a_acc*ds, con a_acc = (motor - aero - rodadura)/m
    for i = 1:M-1
        Ra    = 0.5*p.rho*p.Cd*p.Af*v(i)^2;
        Rr    = p.fr*p.m*p.g;
        a_acc = max((p.Fx_drive_max - Ra - Rr)/p.m, 0);
        v(i+1) = min(v(i+1), sqrt(v(i)^2 + 2*a_acc*d3(i)));
    end

    % Salida
    perfil.v        = v(N+1:2*N);   % perfil final [m/s]
    perfil.v_curva  = v_curva;      % solo el paso 1 (para la gráfica)
    perfil.s        = s;            % distancia recorrida [m]
    perfil.L        = sum(ds);      % longitud de la vuelta [m]
    perfil.kappa    = pista.kappa;
    perfil.P        = pista.P;
    perfil.opciones = o;
end
