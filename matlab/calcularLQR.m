function [K, P, iter] = calcularLQR(Ad, Bd, Q, R)
% CALCULARLQR  Ganancia LQR discreta de horizonte infinito resolviendo la
% ecuación de Riccati por iteración ("hacia atrás en el tiempo").
%
%   [K, P, iter] = calcularLQR(Ad, Bd, Q, R)
%
%   Minimiza  J = sum_{k=0}^{inf} ( x_k' Q x_k + R delta_k^2 )
%   sujeto a  x_{k+1} = Ad x_k + Bd delta_k
%   Solución: delta_k = -K x_k      (ganancia CONSTANTE)
%
% DE DÓNDE SALE (apuntes §4.3; Franklin-Powell-Workman §9.3-9.4; Murray §2.4
% en continuo):
%   Con horizonte finito, el coste óptimo que queda desde el paso k es
%   x_k' P_k x_k ("coste futuro"). P se obtiene hacia atrás:
%      K_k     = (R + Bd' P_{k+1} Bd)^-1  Bd' P_{k+1} Ad
%      P_k     = Q + Ad' P_{k+1} (Ad - Bd K_k)
%   Si se repite muchas veces, P deja de cambiar: ese punto fijo es la
%   solución de la ecuación algebraica de Riccati discreta (DARE) y K pasa a
%   ser constante. Eso es exactamente lo que devuelve dlqr(Ad,Bd,Q,R).
%
% Se programa la iteración (en vez de llamar a dlqr) por dos motivos:
%   1) se ve de dónde sale K (lo que pide el profesor), y
%   2) no depende de la Control System Toolbox.
% Comprobación: si tienes la toolbox, dlqr(Ad,Bd,Q,R) debe dar la misma K.
%
% Ojo: con Ts pequeño (0,002 s) la convergencia necesita miles de
% iteraciones; es barato porque las matrices son 4x4 y solo se hace al
% construir la tabla de ganancias, no en cada paso de simulación.

    P = Q;                       % condición final: coste terminal = Q
    tol = 1e-10;  maxIter = 200000;
    for iter = 1:maxIter
        K    = (R + Bd.'*P*Bd) \ (Bd.'*P*Ad);
        Pn   = Q + Ad.'*P*(Ad - Bd*K);
        Pn   = (Pn + Pn.')/2;    % fuerza simetría (errores de redondeo)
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
