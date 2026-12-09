function perfil = perfilVelocidad(centro, p)
% PERFILVELOCIDAD  Velocidad objetivo en cada punto de la pista (se calcula
% UNA vez, antes de simular, porque la pista se conoce de antemano).
%
%   perfil = perfilVelocidad(centro, p)
%
%   centro : N x 2, línea central de la pista CERRADA (salida de generarPista)
%   p      : parámetros del vehículo. Ajustes opcionales en p.perfil
%            (ver "Ajustes por defecto" más abajo).
%
%   perfil.s      : N x 1, distancia recorrida desde el primer punto [m]
%   perfil.L      : longitud de la vuelta [m]
%   perfil.kappa  : N x 1, curvatura [1/m] (la misma que usan LQR y MPC)
%   perfil.v_curva: N x 1, PASO 1, límite por agarre lateral en cada punto [m/s]
%   perfil.v      : N x 1, PASO 2 y 3, perfil final (con frenadas y aceleraciones)
%   perfil.P      : N x 2, puntos de la pista (para buscar dónde está el coche)
%
% IDEA EN TRES PASOS
%   1) Límite de curva. En una curva de radio R = 1/|kappa| la aceleración
%      lateral es v^2*|kappa|. El neumático da como mucho mu*g, así que
%            v_curva = sqrt( eta * mu_d * g / |kappa| )
%      eta < 1 deja margen para que el control lateral corrija errores.
%      En rectas kappa ~ 0 y v_curva se dispara, por eso se limita a v_max.
%   2) Pasada hacia ATRÁS (frenadas). Recorro la pista al revés y obligo a que
%      se pueda frenar a tiempo:  v(i)^2 <= v(i+1)^2 + 2*a_fren*ds
%   3) Pasada hacia DELANTE (aceleraciones). Recorro la pista en el sentido de
%      la marcha y obligo a que el motor pueda acelerar:
%            v(i+1)^2 <= v(i)^2 + 2*a_acc(v)*ds
%      con a_acc(v) = (Fx_drive_max - aerodinámica(v) - rodadura)/m
%   La pista es cerrada: hago las pasadas sobre 3 vueltas seguidas y me quedo
%   con la del medio, así el final de la vuelta "conoce" la curva del principio.
%
% HIPÓTESIS (para la memoria)
%   - Cuasi-estático: en cada punto el coche está en equilibrio de curva.
%   - Frenada y giro no se reparten el agarre (pasoDinamico satura Fx y Fy por
%     separado, no hay elipse de fricción). Por eso aquí tampoco.
%   - a_fren es más baja que el máximo físico (~14 m/s^2) a propósito: el PI de
%     velocidad no sigue al instante una consigna que baja deprisa.
%
% No toca la planta ni la interfaz pasoDinamico(z,u,p,dt).

    % ---- Ajustes por defecto (cualquiera se cambia con p.perfil.<campo>)
    o.eta    = 0.85;   % fracción del agarre lateral que uso en curva [-]
    o.v_max  = 16;     % tope en recta [m/s]
    o.a_fren = 6;      % deceleración que pido al planificar [m/s^2]
    o.nSuav  = 5;      % suavizado de kappa (igual que LQR y MPC)
    if isfield(p, 'perfil')
        c = fieldnames(p.perfil);
        for k = 1:numel(c), o.(c{k}) = p.perfil.(c{k}); end
    end

    % ---- Pista: curvatura y distancia recorrida (prepararPista ya existe)
    pista = prepararPista(centro, o.nSuav);
    ds = pista.ds;                         % ds(i) = tramo i -> i+1
    N  = numel(ds);
    s  = [0; cumsum(ds(1:end-1))];

    % ---- PASO 1: límite de curva
    v_curva = sqrt(o.eta * p.mu_d * p.g ./ max(abs(pista.kappa), 1e-6));
    v_curva = min(v_curva, o.v_max);

    % ---- 3 vueltas seguidas
    v  = [v_curva; v_curva; v_curva];
    d3 = [ds; ds; ds];
    M  = numel(v);

    % ---- PASO 2: hacia atrás (¿puedo frenar a tiempo?)
    for i = M-1:-1:1
        v(i) = min(v(i), sqrt(v(i+1)^2 + 2*o.a_fren*d3(i)));
    end

    % ---- PASO 3: hacia delante (¿puede el motor acelerar tanto?)
    for i = 1:M-1
        Ra    = 0.5*p.rho*p.Cd*p.Af*v(i)^2;          % aerodinámica [N]
        Rr    = p.fr*p.m*p.g;                        % rodadura [N]
        a_acc = max((p.Fx_drive_max - Ra - Rr)/p.m, 0);
        v(i+1) = min(v(i+1), sqrt(v(i)^2 + 2*a_acc*d3(i)));
    end

    % ---- Me quedo con la vuelta del medio
    perfil.v       = v(N+1:2*N);
    perfil.v_curva = v_curva;
    perfil.s       = s;
    perfil.L       = sum(ds);
    perfil.kappa   = pista.kappa;
    perfil.P       = pista.P;
    perfil.opciones = o;
end
