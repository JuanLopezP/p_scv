function [est, mem] = estimadorEstado(med, u, p, mem, dt)
% ESTIMADORESTADO  EKF GPS + IMU (P5). Implementación de Juan en clase, copiada de
% P5_estimacion_estado_ALUMNO.mlx sin cambios de lógica.
%   [est, mem] = estimadorEstado(med, u, p, mem, dt)
%   Estado del filtro: xh = [X; Y; psi; vx]  (vy y r NO se estiman)
%   mem.xh, mem.P : estimación y covarianza anteriores (semilla en simularE5)
%   Parámetros: p.Q (4x4, proceso), p.R (2x2, GPS)
%   Salida est con los campos que esperan los controladores: X, Y, psi, vx, vy (=0), r (=giróscopo)

    % xh = [X;Y;psi;vx] estado estimado 
    % mem va a guardar xh y la covarianza P
    % 1 - ESTIMACIÓN ANTERIOR
    xh = mem.xh; % guardo mi estado estimado como mi estado anterior
    P = mem.P; % igual para la covarianza 

    X = xh(1); Y = xh(2); psi = xh(3); vx = xh(4); 

    % 2 - PREDICCIÓN CON LA IMU
    r_med = med.gyro; % velocidad de giro medida
    ax_med = med.acc; % aceleración longituinal medida
    xh_pred = [X + vx*cos(psi)*dt;
                Y + vx*sin(psi)*dt;
                psi + r_med*dt;
                vx + ax_med*dt];

    % 2.1 - JACOBIANO F 
    F = [1 0 -vx*sin(psi)*dt, cos(psi)*dt;
        0 1 vx*cos(psi)*dt, sin(psi)*dt; 
        0 0 1 0;
        0 0 0 1 ];

    % propagar la covarianza 
    P_pred = F * P * F.' + p.Q; 


    % 3 - CORRECIÓN CON GPS
    if med.hay_gps 
        z = [med.gps_X; med.gps_Y]; % medida de posición 

        % Actualizar por Kalman
        H = [1 0 0 0; 0 1 0 0]; % matriz de observación para el GPS 
        y = z - H*xh_pred; % innovación 
        S = H*P_pred*H.' + p.R; %Covarianza de la innovación 
        K = P_pred*H.'/S; % ganancia de Kalman
        xh = xh_pred + K*y; % estado corregido 
        P = (eye(4)-K*H)*P_pred; % covarianza corregida! 
    else 
        xh = xh_pred; P = P_pred; % sin GPS, únicamente predicción 
    end 

    mem.xh = xh; mem.P = P;

    % Reempaqueto la info con la forma que esperan los controladores 
    est.X = xh(1);
    est.Y = xh(2); 
    est.psi = xh(3); 
    est.vx = xh(4); 
    est.vy = 0; 
    est.r = med.gyro;
end
