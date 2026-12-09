%% GENERARVIDEOSPRESENTACION  Vídeos y fotos de las pruebas para la presentación final.
% Ejecuta este script desde la carpeta matlab/animacion_v2. Usa las funciones de matlab/
% (simuladores, controladores, planta) SIN modificarlas y las animaciones v2 de esta carpeta.
% Los parámetros son copia de proyecto_scv.mlx (diciembre 2026): si los cambias allí,
% cámbialos también aquí o los vídeos no corresponderán a tus resultados.
%
% Salida (carpeta videos/ junto a este script):
%   E1_aceleracion.mp4, E2_skidpad.mp4, E3_LQR_vs_PP_8ms.mp4, E3_MPC_7ms.mp4, E4_ACC.mp4,
%   E5_EKF_AEB_LQR.mp4 (a media velocidad: la prueba dura menos de 3 s) y portada_E3.png
% Tarda unos minutos (cada vídeo se dibuja fotograma a fotograma). Solo MATLAB base.

clear; close all;
aqui = fileparts(mfilename('fullpath'));
addpath(aqui);  addpath(fullfile(aqui, '..'));
salida = fullfile(aqui, 'videos');  if ~exist(salida, 'dir'), mkdir(salida); end
hacer = struct('E1', true, 'E2', true, 'E3', true, 'E4', true, 'E5', true, 'portada', true);
res = [1280 720];          % sube a [1920 1080] si tu pantalla lo permite (ver LEEME)

%% Parámetros del vehículo (proyecto_scv.mlx)
p = struct();
p.m = 230; p.g = 9.81; p.rho = 1.225; p.Cd = 1.0; p.Af = 1.1; p.fr = 0.022;
p.Fx_drive_max = 2500; p.Fx_brake_max = 5000; p.theta = 0;
p.mu_t = 1.5; p.mu_d = 0.95*p.mu_t;
p.ld = 0.765; p.lt = 0.765; p.Iz = 130; p.Cad = 35000; p.Cat = 50000;
p.delta_max = 0.5;  p.Ld0 = 2; p.kLd = 0.3;  p.k_st = 5; p.ks_st = 1;
p.lqr.R = 1/p.delta_max^2;
p.mpc.Ts = 0.05; p.mpc.N = 20; p.mpc.Q = diag([1/0.10^2, 1/1.0^2, 1/0.10^2, 1/1.0^2]);
p.mpc.R = 1/p.delta_max^2; p.mpc.S = 1/0.05^2; p.mpc.ddmax = 3.0; p.mpc.restricciones = true;
p.mpc.usar_preview = true; p.mpc.usar_agarre = false; p.mpc.solver = 'auto';
p0 = p;

%% E1 · Aceleración y frenada
if hacer.E1
    p = p0;  p.x_meta = 75;  p.x_box = 100;
    ctrl = struct('v_cru', 25, 'x_fren', p.x_meta + 3, 'Kp', 800, 'Ki', 200);
    hist = simularE1(zeros(6,1), p, ctrl, 0.005, 20);
    animarE1_v2(hist, p, ctrl, 'video', fullfile(salida, 'E1_aceleracion.mp4'), 'resolucion', res);
end

%% E2 · Skidpad (dinámico + cinemático)
if hacer.E2
    p = p0;  ctrl = struct('v_skid', 5, 'Kp', 800, 'Ki', 200);
    geom.R_in = 15.25/2;  geom.R_out = geom.R_in + 3;  geom.R = (geom.R_in + geom.R_out)/2;
    z0 = [0; -geom.R; 0; ctrl.v_skid; 0; 0];  dt = 0.002;  Tmax = 2.5*2*pi*geom.R/ctrl.v_skid;
    histCin = simularE2(z0, p, ctrl, geom, dt, Tmax, @pasoCinematico);
    histDin = simularE2(z0, p, ctrl, geom, dt, Tmax, @pasoDinamico);
    animarE2_v2(histDin, geom, p, 'histCin', histCin, 'video', fullfile(salida, 'E2_skidpad.mp4'), 'resolucion', res);
end

%% E3 · Autocross: LQR vs Pure Pursuit a 8 m/s, y MPC a 7 m/s
if hacer.E3 || hacer.portada
    p = p0;  p.v_set = 8;  p.dt = 0.002;  p.Kp_v = 800;  p.Ki_v = 200;
    [centro, cono_izq, cono_der] = generarPista(3.0);  p.path = centro;
    dir0 = atan2(centro(2,2)-centro(1,2), centro(2,1)-centro(1,1));
    z0 = [centro(1,1); centro(1,2); dir0; p.v_set*0.5; 0; 0];
    p.elegir_modelo = 1;  pPP = p;   hPP  = simularE3_conDelta(z0, p, centro, p.dt);
    p.elegir_modelo = 3;  pLQR = p;  hLQR = simularE3_conDelta(z0, p, centro, p.dt);
    fprintf('E3 8 m/s: error máx PP = %.2f m | LQR = %.2f m\n', max(abs(hPP.ect)), max(abs(hLQR.ect)));
    if hacer.E3
        animarE3_v2(hLQR, centro, cono_izq, cono_der, pLQR, 'hist2', hPP, 'nombres', {'LQR', 'Pure Pursuit'}, ...
                    'video', fullfile(salida, 'E3_LQR_vs_PP_8ms.mp4'), 'resolucion', res);
        p.v_set = 7;  p.elegir_modelo = 4;
        z0(4) = p.v_set*0.5;
        hMPC = simularE3_conDelta(z0, p, centro, p.dt);
        animarE3_v2(hMPC, centro, cono_izq, cono_der, p, 'video', fullfile(salida, 'E3_MPC_7ms.mp4'), 'resolucion', res);
    end
    if hacer.portada
        animarE3_v2(hLQR, centro, cono_izq, cono_der, pLQR, 'camara', 'tv', 'hud', false, 'foto', 14.5, ...
                    'fotoArchivo', fullfile(salida, 'portada_E3.png'), 'resolucion', res);
        close(gcf);
    end
end

%% E4 · ACC
if hacer.E4
    p = p0;  p.d0 = 6; p.h = 1.5; p.Kv = 1.5; p.Kg = 0.4; p.Kd = 1.0; p.jerk_max = 2.5;
    p.v_set = 15;  p.dt = 0.002;  esc.lead_X0 = 30;  esc.Tmax = 30;
    hist = simularE4(zeros(6,1), p, esc, p.dt);
    animarE4_v2(hist, p, 'video', fullfile(salida, 'E4_ACC.mp4'), 'resolucion', res);
end

%% E5 · EKF + AEB con LQR (R x 1000)
if hacer.E5
    p = p0;  p.d0 = 6; p.h = 1.5; p.Kv = 1.5; p.Kg = 0.4; p.Kd = 1.0; p.jerk_max = 30;
    p.gps_sigma = 0.5; p.acc_sigma = 0.2; p.gyro_sigma = 0.01; p.gps_cada = 25; p.gps_corte = []; p.gyro_bias = 0;
    p.Q = diag([0.02, 0.02, 0.005, 0.10].^2);  p.R = diag([p.gps_sigma, p.gps_sigma].^2);
    p.ttc_umbral = 2.0;  p.v_set = 8;  p.dt = 0.002;
    p.elegir_modelo = 3;  p.lqr.R = 1000/p.delta_max^2;
    [centro, cono_izq, cono_der] = generarPista(3.0);
    idx_obs = round(size(centro,1)*0.14);  obst.X = centro(idx_obs,1);  obst.Y = centro(idx_obs,2);
    rng(1);
    dir0 = atan2(centro(2,2)-centro(1,2), centro(2,1)-centro(1,1));
    z0 = [centro(1,1); centro(1,2); dir0; p.v_set*0.5; 0; 0];
    hist = simularE5(z0, p, centro, obst, p.dt);
    animarE5_v2(hist, centro, cono_izq, cono_der, obst, p, 'velocidad', 0.5, ...
                'video', fullfile(salida, 'E5_EKF_AEB_LQR.mp4'), 'resolucion', res);
end
fprintf('Listo. Vídeos en %s\n', salida);
