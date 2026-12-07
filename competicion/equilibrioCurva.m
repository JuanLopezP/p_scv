function [xs, us] = equilibrioCurva(A, B, E, vx)
% EQUILIBRIOCURVA  (Nivel 3) Estado y volante de equilibrio del modelo
% interno en una curva de curvatura constante kappa = 1 (todo es lineal en
% kappa: para otra curvatura basta multiplicar por kappa).
%
%   [xs, us] = equilibrioCurva(A, B, E, vx)
%
%   xs : 4 x 1, estado de equilibrio por unidad de kappa
%   us : volante de equilibrio por unidad de kappa
%
% Se impone:  0 = A xs + B us + E*(vx*1)   (régimen permanente)
%             e_y = 0                       (sobre la línea)
% 5 ecuaciones, 5 incógnitas [xs; us]. (Con el modelo discreto ZOH el
% equilibrio es el mismo.)
%
% POR QUÉ HACE FALTA: el MPC penaliza R*delta^2. En una curva el coche
% NECESITA delta ~= 0 (us*kappa = L*kappa + Kv*ay, Ackermann + subviraje) y
% también e_psi ~= 0 (ángulo de deriva). Si se penaliza alejarse de CERO, el
% óptimo acepta un poco de error lateral para ahorrar volante (desvío en
% curva, lo mismo que le pasaba al LQR sin prealimentación). Por eso el
% coste penaliza alejarse del equilibrio: (x - xs*kappa) y (delta - us*kappa).
% Es la versión MPC de la prealimentación del LQR (tablaGananciasLQR).

    M   = [A, B;
           1 0 0 0, 0];
    sol = M \ [-E*vx; 0];
    xs  = sol(1:4);
    us  = sol(5);
end