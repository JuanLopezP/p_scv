function hist = simularE5_vueltas(z0, p, centro, dt)
% SIMULARE5_VUELTAS  E5 sin obstáculo a varias vueltas: reconocimiento + mapa + perfil que mejora.
%   hist = simularE5_vueltas(z0, p, centro, dt)
% Es simularE5_perfil sin el obstáculo (no hay frenadoEmergencia) y con un "modo" por vuelta:
%   Vuelta 1 (reconocimiento): no conoce la pista entera, así que no puede planificar
%       velocidad. Va a velocidad constante p.vueltas.v_recon. Mientras, guarda su posición
%       ESTIMADA (EKF): eso es el mapa.
%   Vuelta 2: mapa = trayectoria estimada de la vuelta 1, filtrada (mapaVuelta).
%       Perfil de velocidad sobre el mapa con los ajustes prudentes de E5 (p.perfil).
%   Vuelta 3 y siguientes: adaptarPerfil sube (o baja) v_max (y eta si d_eta > 0) según el error lateral
%       medio que el coche ESTIMA respecto al mapa en la vuelta anterior.
% Hipótesis (declararla en la memoria): en la vuelta 1 el control lateral usa la línea
% central 'centro' solo de forma local (el punto de anticipación, el tramo cercano). Equivale
% a ver bien los conos cercanos, pero sin mapa global: por eso no hay perfil en esa vuelta.
% Con p.vueltas.modo = 'conocido' el coche tiene el path desde el principio (referencia:
% todas las vueltas con 'centro' y el perfil prudente de p.perfil, como E5).
% Ajustes en p.vueltas (ver valores por defecto abajo).

    % ---- Ajustes por defecto (se cambian con p.vueltas.<campo>)
    o.n        = 3;        % vueltas a dar
    o.modo     = 'aprende';% 'aprende' | 'conocido'
    o.v_recon  = 6;        % velocidad de la vuelta de reconocimiento [m/s]
    o.nArm    = 15;       % armónicos de Fourier del mapa (quita el ruido del EKF)
    o.e_umbral = 0.35;     % error lateral estimado MEDIO por debajo del cual se atreve a subir [m]
    o.d_eta    = 0;        % cuánto sube/baja eta por vuelta. 0: las curvas no se tocan, porque el
                           % mapa da la curvatura con error (~20 % menos en la curva más cerrada)
                           % y con eta = 0,8 el MPC se salía de la pista en la vuelta 3
    o.d_vmax   = 3;        % cuánto sube/baja v_max por vuelta [m/s] (en esta pista es lo que da tiempo)
    o.eta_max  = 0.85;     % topes (los de E3, con estado perfecto)
    o.vmax_max = 16;
    o.Tmax     = 150;      % tiempo máximo de simulación [s]
    if isfield(p,'vueltas')
        c = fieldnames(p.vueltas);
        for i = 1:numel(c), o.(c{i}) = p.vueltas.(c{i}); end
    end
    t_ant = 0.4;
    if isfield(p,'perfil') && isfield(p.perfil,'t_ant'), t_ant = p.perfil.t_ant; end
    conocido = strcmp(o.modo, 'conocido');

    % ---- Modo de la vuelta 1
    vuelta = 1;
    path_act = centro;
    ajuste = struct('eta', p.perfil.eta, 'v_max', p.perfil.v_max);  % ajuste para la vuelta 2
    if conocido
        perfil_act = perfilVelocidad(centro, p);   % path conocido: perfil desde el principio
    else
        perfil_act = [];                           % reconocimiento: velocidad constante
    end

    z = z0;
    % Memorias de cada módulo
    mem_e.xh = z0(1:4);  mem_e.P = diag([1 1 0.2 1]);     % EKF (semilla)
    mem_l.Fx_prev = 0;                                    % longitudinal (jerk)
    mem_a.idx = 1;                                        % lateral (progreso)
    u = [0;0];                                            % comando previo
    armada = false;                                       % detector de vuelta (como E3)
    k_ini = 1;                                            % primer paso de la vuelta actual

    Nmax = round(o.Tmax/dt);  k_fin = Nmax;
    t=zeros(1,Nmax); X=zeros(1,Nmax); Y=zeros(1,Nmax); PSI=zeros(1,Nmax); VX=zeros(1,Nmax);
    Xh=zeros(1,Nmax); Yh=zeros(1,Nmax); PSIh=zeros(1,Nmax); VXh=zeros(1,Nmax);
    ECT=zeros(1,Nmax); ECTH=zeros(1,Nmax); FX=zeros(1,Nmax); DEL=zeros(1,Nmax);
    GX=NaN(1,Nmax); GY=NaN(1,Nmax); VREF=zeros(1,Nmax); VUE=zeros(1,Nmax);
    tVueltas = [];  mapa = [];  perfiles = {perfil_act};  ajustes = [];  eMedEst = [];

    for k = 1:Nmax
        % (1) SENSORES  (2) ESTIMADOR: igual que E5
        med = sensores(z, u, p, k);
        [est, mem_e] = estimadorEstado(med, u, p, mem_e, dt);
        % (3) LONGITUDINAL: consigna constante en reconocimiento, perfil después
        if isempty(perfil_act)
            ref.v_set = o.v_recon;
        else
            ref.v_set = velocidadPerfil(perfil_act, est.X, est.Y, est.vx, t_ant);
        end
        ref.lead_X = est.X + 1e6;  ref.lead_vx = ref.v_set;
        [Fx, mem_l] = controlLongitudinal(est, ref, p, mem_l);
        % (4) LATERAL sobre el path de esta vuelta
        [delta, mem_a] = controlLateral(est, path_act, p, mem_a);
        u = [Fx; delta];
        % (5) PLANTA
        z = pasoDinamico(z, u, p, dt);
        % Registro
        t(k)=(k-1)*dt; X(k)=z(1); Y(k)=z(2); PSI(k)=z(3); VX(k)=z(4);
        Xh(k)=est.X; Yh(k)=est.Y; PSIh(k)=est.psi; VXh(k)=est.vx;
        ECT(k)  = errorLateral(z(1), z(2), centro);        % real, respecto a la pista
        ECTH(k) = errorLateral(est.X, est.Y, path_act);    % lo que el coche cree, respecto a SU path
        FX(k)=Fx; DEL(k)=delta; VREF(k)=ref.v_set; VUE(k)=vuelta;
        if med.hay_gps, GX(k)=med.gps_X; GY(k)=med.gps_Y; end

        % ---- Detector de vuelta (posición real, como simularE3_perfil)
        d_ini = hypot(z(1)-centro(1,1), z(2)-centro(1,2));
        if ~armada && d_ini > 10, armada = true; end
        if armada && d_ini < 2
            armada = false;
            tVueltas(end+1) = t(k);                         %#ok<AGROW>
            eMedEst(end+1)  = mean(abs(ECTH(k_ini:k)));      %#ok<AGROW>
            if vuelta == o.n, k_fin = k; break; end
            % Preparar la vuelta siguiente
            if ~conocido
                if vuelta == 1
                    mapa = mapaVuelta(Xh(k_ini:k), Yh(k_ini:k), size(centro,1), o.nArm, centro(1,:));
                    path_act = mapa;                         % a partir de ahora sigue SU mapa
                else
                    ajuste = adaptarPerfil(ajuste, eMedEst(end), o);
                end
                pk = p;  pk.perfil.eta = ajuste.eta;  pk.perfil.v_max = ajuste.v_max;
                perfil_act = perfilVelocidad(path_act, pk);
                ajustes = [ajustes; ajuste.eta, ajuste.v_max];   %#ok<AGROW>
                % El lateral guarda datos del path viejo (PP: idx; MPC: la pista entera):
                % hay que reiniciar su memoria o seguiría usando el path anterior sin avisar.
                mem_a = struct('idx', 1);
            end
            perfiles{end+1} = perfil_act;                  %#ok<AGROW>
            vuelta = vuelta + 1;
            k_ini = k + 1;
        end
    end
    f = 1:k_fin;
    hist.t=t(f); hist.X=X(f); hist.Y=Y(f); hist.psi=PSI(f); hist.vx=VX(f);
    hist.Xh=Xh(f); hist.Yh=Yh(f); hist.psih=PSIh(f); hist.vxh=VXh(f);
    hist.ect=ECT(f); hist.ect_est=ECTH(f); hist.Fx=FX(f); hist.delta=DEL(f);
    hist.gps_X=GX(f); hist.gps_Y=GY(f); hist.v_ref=VREF(f); hist.vuelta=VUE(f);
    hist.tVueltas = tVueltas;                 % instante en que acaba cada vuelta [s]
    hist.dur = diff([0, tVueltas]);           % duración de cada vuelta [s]
    hist.eMedEst = eMedEst;                   % error lateral estimado medio por vuelta [m]
    hist.mapa = mapa;  hist.perfiles = perfiles;  hist.ajustes = ajustes;  hist.opciones = o;
    % Campos de E5 para poder usar animarE5 (no hay obstáculo)
    hist.d_obs = inf(size(f));  hist.stop = false(size(f));
end
