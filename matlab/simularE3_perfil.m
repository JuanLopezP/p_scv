function hist = simularE3_perfil(z0, p, centro, dt)
% SIMULARE3_PERFIL  Autocross (E3) con PERFIL DE VELOCIDAD en vez de v_set fijo.
%   Copia de simularE3 (misma entrada y salida) con UN cambio: la consigna del
%   PI ya no es p.v_set, sino la del perfil en el punto donde está el coche.
%   Además registra v_ref, Fx, delta y a_y para las gráficas.
%
%   hist = simularE3_perfil(z0, p, centro, dt)
%
%   Ajustes opcionales: p.perfil.* (ver perfilVelocidad) y p.perfil.t_ant
%   (anticipación de la consulta, ver velocidadPerfil).
    perfil = perfilVelocidad(centro, p);             % UNA vez, antes de correr
    t_ant = 0.4;
    if isfield(p,'perfil') && isfield(p.perfil,'t_ant'), t_ant = p.perfil.t_ant; end

    z = z0;
    mem_lat.idx = 1;  e_int = 0;
    Nmax = 60000;
    t=zeros(1,Nmax); X=zeros(1,Nmax); Y=zeros(1,Nmax); PSI=zeros(1,Nmax);
    VX=zeros(1,Nmax); ECT=zeros(1,Nmax); VREF=zeros(1,Nmax);
    FX=zeros(1,Nmax); DEL=zeros(1,Nmax); AY=zeros(1,Nmax); S=zeros(1,Nmax);
    vuelta_ini = false;  k_fin = Nmax;
    ctrl.Kp = p.Kp_v;  ctrl.Ki = p.Ki_v;
    for k = 1:Nmax
        est.X=z(1); est.Y=z(2); est.psi=z(3); est.vx=z(4); est.vy=z(5); est.r=z(6);
        % Control lateral (el que elija p.elegir_modelo)
        [delta, mem_lat] = controlLateral(est, centro, p, mem_lat);
        % >>> ÚNICO CAMBIO respecto a simularE3: consigna desde el perfil
        [v_ref, s0] = velocidadPerfil(perfil, z(1), z(2), z(4), t_ant);
        [Fx, e_int] = controlVelocidadSimple(v_ref, z(4), e_int, dt, ctrl, p);
        % Planta (sin cambios)
        z = pasoDinamico(z, [Fx; delta], p, dt);
        % Registro
        t(k)=(k-1)*dt; X(k)=z(1); Y(k)=z(2); PSI(k)=z(3); VX(k)=z(4);
        ECT(k) = errorLateral(z(1), z(2), centro);
        VREF(k)=v_ref; FX(k)=Fx; DEL(k)=delta; AY(k)=z(4)*z(6); S(k)=s0;
        % ¿Vuelta completa?
        d_ini = hypot(z(1)-centro(1,1), z(2)-centro(1,2));
        if ~vuelta_ini && d_ini > 10, vuelta_ini = true; end
        if vuelta_ini && d_ini < 2 && k > 100, k_fin = k; break; end
    end
    f=1:k_fin;
    hist.t=t(f); hist.X=X(f); hist.Y=Y(f); hist.psi=PSI(f); hist.vx=VX(f); hist.ect=ECT(f);
    hist.v_ref=VREF(f); hist.Fx=FX(f); hist.delta=DEL(f); hist.ay=AY(f); hist.s=S(f);
    hist.perfil = perfil;
end
