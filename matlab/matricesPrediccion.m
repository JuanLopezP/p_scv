function [Phi, Gam, Lam] = matricesPrediccion(Ad, Bd, Ed, N)
% MATRICESPREDICCION  Predicción de todo el horizonte de una vez.
%   [Phi, Gam, Lam] = matricesPrediccion(Ad, Bd, Ed, N)
% Aplicando el modelo i veces, todos los estados futuros quedan como
%    X = Phi*x0 + Gam*U + Lam*W
% con U los volantes (lo que busca el MPC) y W = vx*kappa la curva que viene.
% Gam es triangular inferior: el volante de ahora no cambia el pasado.
% Ref. externa: Borrelli, Bemporad y Morari (2017), cap. 8.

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