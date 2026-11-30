function [Ad, Bd, Q, R] = modeloEuler(p)
% Modelo en errores (apuntes §3.3) a v_x = v_set, discretizado con Euler
% (Ad = I + A*dt, Bd = B*dt), y pesos de Bryson. Lo usan los niveles 0-3.
    vx = p.v_set; m=p.m; Iz=p.Iz; ld=p.ld; lt=p.lt; Cd=p.Cad; Ct=p.Cat;
    A = [0 1 0 0;
         0 -(Cd+Ct)/(m*vx) (Cd+Ct)/m (-Cd*ld+Ct*lt)/(m*vx);
         0 0 0 1;
         0 -(Cd*ld-Ct*lt)/(Iz*vx) (Cd*ld-Ct*lt)/Iz -(Cd*ld^2+Ct*lt^2)/(Iz*vx)];
    B = [0; Cd/m; 0; Cd*ld/Iz];
    Ad = eye(4) + A*p.dt;  Bd = B*p.dt;
    Q = diag([1/0.1^2, 1, 1/0.1^2, 1]);  R = 1/p.delta_max^2;   % Bryson
end
