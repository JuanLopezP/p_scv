function med = sensores(z, u, p, k)
% SENSORES  Modelo de sensores de la P5 (profesor): GPS con ruido e intermitente + IMU con ruido.
%   med = sensores(z, u, p, k)
%   z : estado VERDADERO [X;Y;psi;vx;vy;r]   u : comando previo [Fx;delta]   k : índice del paso
%   med.acc, med.gyro          -> IMU (cada paso)
%   med.hay_gps, med.gps_X/Y   -> GPS (1 de cada p.gps_cada pasos; NaN si no hay)
%   Parámetros: p.gps_sigma, p.acc_sigma, p.gyro_sigma, p.gps_cada, p.gps_corte, p.gyro_bias, p.dt
%   Copiado sin cambios de P5_estimacion_estado_ALUMNO.mlx.
    vx=z(4); vy=z(5); r=z(6); Fx=u(1);

    Fx_max = (p.mu_d*p.lt + p.mu_t*p.ld)*p.m*p.g/(p.ld + p.lt);
    Fx = max(min(Fx, Fx_max), -Fx_max);

    Faero=0.5*p.rho*p.Cd*p.Af*vx^2; Frod=p.fr*p.m*p.g*cos(p.theta);
    Fpend=p.m*p.g*sin(p.theta);

    ax_true = (Fx - Faero - sign(vx)*Frod - Fpend)/p.m + vy*r;
    
    % IMU 
    med.acc  = ax_true + p.acc_sigma*randn;
    med.gyro = r + p.gyro_bias + p.gyro_sigma*randn;

    % GPS (1 de cada p.gps_cada pasos), salvo durante un apagón (p.gps_corte)
    t = (k-1)*p.dt;
    en_corte = ~isempty(p.gps_corte) && t >= p.gps_corte(1) && t <= p.gps_corte(2);
    med.hay_gps = (mod(k-1, p.gps_cada) == 0) && ~en_corte;
    if med.hay_gps
        med.gps_X = z(1) + p.gps_sigma*randn;
        med.gps_Y = z(2) + p.gps_sigma*randn;
    else
        med.gps_X = NaN;  med.gps_Y = NaN;
    end
end
