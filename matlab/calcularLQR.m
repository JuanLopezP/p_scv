function [K, P, iter] = calcularLQR(Ad, Bd, Q, R)
% CALCULARLQR  Ganancia K del LQR discreto resolviendo Riccati a mano.
%   [K, P, iter] = calcularLQR(Ad, Bd, Q, R)
% Minimiza J = suma de (x'Qx + R*delta^2) con x(k+1) = Ad*x + Bd*delta.
% Itero hacia atrás en el tiempo:
%    K = (R + Bd'P Bd)^-1 Bd'P Ad
%    P = Q + Ad'P (Ad - Bd K)
% hasta que P deja de cambiar. Ese K es el mismo que da dlqr.
% Lo hago a mano para ver de dónde sale K y para no depender de la toolbox.
% Con dt = 2 ms necesita miles de iteraciones, pero solo se hace una vez.

    P = Q;                       % al final del horizonte solo queda Q
    tol = 1e-10;  maxIter = 200000;
    for iter = 1:maxIter
        K    = (R + Bd.'*P*Bd) \ (Bd.'*P*Ad);
        Pn   = Q + Ad.'*P*(Ad - Bd*K);
        Pn   = (Pn + Pn.')/2;    % fuerzo simetría (redondeo)
        if max(abs(Pn(:) - P(:))) <= tol*max(1, max(abs(Pn(:))))
            P = Pn;  break;
        end
        P = Pn;
    end
    K = (R + Bd.'*P*Bd) \ (Bd.'*P*Ad);

    if iter == maxIter
        warning('calcularLQR: Riccati no ha convergido en %d iteraciones', maxIter);
    end
end
