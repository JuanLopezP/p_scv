function [xs, us] = equilibrioCurva(A, B, E, vx)
% EQUILIBRIOCURVA  Estado y volante de equilibrio en una curva (por unidad de kappa).
%   [xs, us] = equilibrioCurva(A, B, E, vx)
% Impongo régimen permanente (0 = A xs + B us + E vx) y e_y = 0.
% En curva el coche necesita volante y algo de e_psi (deriva). Si el MPC
% penalizara alejarse de cero, aceptaría error lateral para ahorrar volante.
% Por eso penalizo alejarse de este equilibrio. Es la prealimentación del LQR
% pero en versión MPC.

    M   = [A, B;
           1 0 0 0, 0];
    sol = M \ [-E*vx; 0];
    xs  = sol(1:4);
    us  = sol(5);
end