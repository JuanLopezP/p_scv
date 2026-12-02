function [Phi, Gam, Lam] = matricesPrediccion(Ad, Bd, Ed, N)
% MATRICESPREDICCION  (Nivel 2) Predicción "condensada" del modelo interno:
% todos los estados futuros en función del estado actual y de las entradas.
%
%   [Phi, Gam, Lam] = matricesPrediccion(Ad, Bd, Ed, N)
%
%   Modelo:   x_{i+1} = Ad x_i + Bd u_i + Ed w_i      (u = delta, w = vx*kappa)
%   Apilado:  X = Phi*x0 + Gam*U + Lam*W
%       X = [x_1; x_2; ...; x_N]          (4N x 1)
%       U = [u_0; u_1; ...; u_{N-1}]      (N x 1)   <- incógnitas del MPC
%       W = [w_0; w_1; ...; w_{N-1}]      (N x 1)   <- curvatura futura (conocida)
%
% DE DÓNDE SALE: aplicando el modelo i veces,
%   x_i = Ad^i x0 + sum_{j=0}^{i-1} Ad^(i-1-j) (Bd u_j + Ed w_j)
% El bloque (i, j) de Gam es Ad^(i-1-j)*Bd si j < i y 0 si j >= i (la entrada
% de ahora no afecta al pasado: matriz triangular inferior por bloques).
% Lam es igual cambiando Bd por Ed.
%
% Ref.: Borrelli, Bemporad, Morari (2017), Predictive Control for Linear and
% Hybrid Systems, cap. 8 ("batch approach"). Bibliografía externa.

    n = size(Ad,1);
    Phi = zeros(n*N, n);
    Gam = zeros(n*N, N);
    Lam = zeros(n*N, N);

    % Potencias de Ad: Apow{k+1} = Ad^k
    Apow = cell(N+1,1);  Apow{1} = eye(n);
    for k = 1:N, Apow{k+1} = Ad*Apow{k}; end

    for i = 1:N
        filas = (i-1)*n + (1:n);
        Phi(filas, :) = Apow{i+1};
        for j = 0:i-1
            Gam(filas, j+1) = Apow{i-j} * Bd;     % Ad^(i-1-j) * Bd
            Lam(filas, j+1) = Apow{i-j} * Ed;
        end
    end
end