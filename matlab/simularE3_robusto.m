function hist = simularE3_robusto(z0, p_ctrl, p_planta, centro, dt)
% Copia de simularE3_conDelta en la que el CONTROLADOR usa p_ctrl (lo que
% "cree" que es el coche) y la PLANTA (pasoDinamico) usa p_planta (el coche
% "real"). Solo para el ensayo de robustez; el simulador del profesor no se toca.
    z = z0;
    mem_lat.idx = 1;  e_int = 0;
    Nmax = 60000;
    t=zeros(1,Nmax); X=zeros(1,Nmax); Y=zeros(1,Nmax); PSI=zeros(1,Nmax);
    VX=zeros(1,Nmax); DEL=zeros(1,Nmax); AY=zeros(1,Nmax);
    vuelta_ini = false;  k_fin = Nmax;
    ctrl.Kp = p_ctrl.Kp_v;  ctrl.Ki = p_ctrl.Ki_v;
    for k = 1:Nmax
        est.X=z(1); est.Y=z(2); est.psi=z(3); est.vx=z(4); est.vy=z(5); est.r=z(6);
        [delta, mem_lat] = controlLateral(est, centro, p_ctrl, mem_lat);
        [Fx, e_int] = controlVelocidadSimple(p_ctrl.v_set, z(4), e_int, dt, ctrl, p_ctrl);
        z = pasoDinamico(z, [Fx; delta], p_planta, dt);
        t(k)=(k-1)*dt; X(k)=z(1); Y(k)=z(2); PSI(k)=z(3); VX(k)=z(4);
        DEL(k) = delta;  AY(k) = z(4)*z(6);
        d_ini = hypot(z(1)-centro(1,1), z(2)-centro(1,2));
        if ~vuelta_ini && d_ini > 10, vuelta_ini = true; end
        if vuelta_ini && d_ini < 2 && k > 100, k_fin = k; break; end
        if k > 2000 && abs(z(2)) > 60, k_fin = k; break; end   % se sale de la pista
    end
    f=1:k_fin;
    hist.t=t(f); hist.X=X(f); hist.Y=Y(f); hist.psi=PSI(f); hist.vx=VX(f);
    hist.delta=DEL(f); hist.ay=AY(f);
end
