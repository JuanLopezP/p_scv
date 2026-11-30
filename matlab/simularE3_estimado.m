function hist = simularE3_estimado(z0, p, centro, dt)
% Autocross E3 (sin obstáculo) en el que los controladores reciben el estado
% ESTIMADO por el EKF de la P5 (sensores + estimadorEstado) en lugar del real.
% Mismo orden que simularE5: sensores -> estimador -> velocidad -> lateral -> planta.
% Solo para ensayos; los simuladores del profesor no se tocan.
    z = z0;
    mem_e.xh = z0(1:4);  mem_e.P = diag([1 1 0.2 1]);   % EKF (semilla, igual que E5)
    mem_lat.idx = 1;  e_int = 0;  u = [0;0];
    ctrl.Kp = p.Kp_v;  ctrl.Ki = p.Ki_v;
    Nmax = 60000;  k_fin = Nmax;
    t=zeros(1,Nmax); X=zeros(1,Nmax); Y=zeros(1,Nmax); PSI=zeros(1,Nmax); VX=zeros(1,Nmax);
    Xh=zeros(1,Nmax); Yh=zeros(1,Nmax); DEL=zeros(1,Nmax); AY=zeros(1,Nmax);
    vuelta_ini = false;
    for k = 1:Nmax
        med = sensores(z, u, p, k);
        [est, mem_e] = estimadorEstado(med, u, p, mem_e, dt);
        if isfield(p,'usar_vy_real') && p.usar_vy_real, est.vy = z(5); end  % ensayo: vy "perfecta"
        [Fx, e_int] = controlVelocidadSimple(p.v_set, est.vx, e_int, dt, ctrl, p);
        [delta, mem_lat] = controlLateral(est, centro, p, mem_lat);
        u = [Fx; delta];
        z = pasoDinamico(z, u, p, dt);
        t(k)=(k-1)*dt; X(k)=z(1); Y(k)=z(2); PSI(k)=z(3); VX(k)=z(4);
        Xh(k)=est.X; Yh(k)=est.Y; DEL(k)=delta; AY(k)=z(4)*z(6);
        d_ini = hypot(z(1)-centro(1,1), z(2)-centro(1,2));
        if ~vuelta_ini && d_ini > 10, vuelta_ini = true; end
        if vuelta_ini && d_ini < 2 && k > 100, k_fin = k; break; end
        if k > 2000 && abs(z(2)) > 60, k_fin = k; break; end
    end
    f = 1:k_fin;
    hist.t=t(f); hist.X=X(f); hist.Y=Y(f); hist.psi=PSI(f); hist.vx=VX(f);
    hist.Xh=Xh(f); hist.Yh=Yh(f); hist.delta=DEL(f); hist.ay=AY(f);
end
