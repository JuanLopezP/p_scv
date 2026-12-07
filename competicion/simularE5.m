function hist = simularE5(z0, p, centro, obst, dt)
% SIMULARE5  Autocross con estado ESTIMADO (EKF) + frenado de emergencia (TTC). Prueba de la P5.
%   hist = simularE5(z0, p, centro, obst, dt)
%   Es el simulador de la P5 (allí se llama simularE4); renombrado a E5 porque en el
%   proyecto simularE4 ya es el ACC. Lógica del bucle idéntica a la del profesor, con dos
%   diferencias que NO cambian el resultado:
%     - el control lateral pasa por el selector controlLateral (p.elegir_modelo), como en E3;
%       con p.elegir_modelo = 1 (Pure Pursuit) es exactamente el caso de la P5.
%     - se registran más señales (ect, Fx, delta, psi estimado, GPS) para gráficas y animarE5.
%   Orden del ciclo (P5): sensores -> estimador -> longitudinal -> lateral -> emergencia -> planta
    z = z0; 
    % Memorias de cada módulo
    mem_e.xh = z0(1:4);  mem_e.P = diag([1 1 0.2 1]);     % EKF (semilla)
    mem_l.Fx_prev = 0;                                    % longitudinal (jerk)
    mem_a.idx = 1;                                        % lateral (progreso)
    mem_s.latched = false;                                % emergencia (cerrojo)
    u = [0;0];                                            % comando previo

    Nmax = 40000;  k_fin = Nmax;
    t=zeros(1,Nmax); X=zeros(1,Nmax); Y=zeros(1,Nmax); PSI=zeros(1,Nmax); VX=zeros(1,Nmax);
    Xh=zeros(1,Nmax); Yh=zeros(1,Nmax); PSIh=zeros(1,Nmax); VXh=zeros(1,Nmax);
    DOBS=zeros(1,Nmax); STOP=false(1,Nmax); ECT=zeros(1,Nmax); FX=zeros(1,Nmax); DEL=zeros(1,Nmax);
    GX=NaN(1,Nmax); GY=NaN(1,Nmax);
    for k = 1:Nmax
        % (1) SENSORES (a partir del estado verdadero y el comando previo)
        med = sensores(z, u, p, k);
        % (2) ESTIMADOR (EKF)
        [est, mem_e] = estimadorEstado(med, u, p, mem_e, dt);
        % (3) LONGITUDINAL (P3): sin líder -> control de velocidad puro
        ref.v_set = p.v_set;  ref.lead_X = est.X + 1e6;  ref.lead_vx = p.v_set;
        [Fx, mem_l] = controlLongitudinal(est, ref, p, mem_l);
        % (4) LATERAL: selector (1 PP | 2 Stanley | 3 LQR) sobre la línea central
        [delta, mem_a] = controlLateral(est, centro, p, mem_a);
        % (5) EMERGENCIA (TTC)
        [stop, mem_s] = frenadoEmergencia(est, obst, p, mem_s);
        if stop, Fx = -p.Fx_brake_max; end          % override: frenada máxima (la planta la limita al agarre)
        u = [Fx; delta];
        % (6) PLANTA (P2) — avanza el estado VERDADERO
        z = pasoDinamico(z, u, p, dt);
        % Registro
        t(k)=(k-1)*dt; X(k)=z(1); Y(k)=z(2); PSI(k)=z(3); VX(k)=z(4);
        Xh(k)=est.X; Yh(k)=est.Y; PSIh(k)=est.psi; VXh(k)=est.vx;
        DOBS(k)=hypot(z(1)-obst.X, z(2)-obst.Y); STOP(k)=stop;
        ECT(k)=errorLateral(z(1), z(2), centro);  FX(k)=Fx;  DEL(k)=delta;
        if med.hay_gps, GX(k)=med.gps_X; GY(k)=med.gps_Y; end
        % Fin: parado tras disparar la emergencia
        if stop && z(4) < 0.1 && k > 50, k_fin = k; break; end
    end
    f=1:k_fin;
    hist.t=t(f); hist.X=X(f); hist.Y=Y(f); hist.psi=PSI(f); hist.vx=VX(f);
    hist.Xh=Xh(f); hist.Yh=Yh(f); hist.psih=PSIh(f); hist.vxh=VXh(f);
    hist.d_obs=DOBS(f); hist.stop=STOP(f);
    hist.ect=ECT(f); hist.Fx=FX(f); hist.delta=DEL(f);
    hist.gps_X=GX(f); hist.gps_Y=GY(f);
end
