function K = gananciaLQR_Euler(p)
% K con dlqr sobre el modelo de modeloEuler (niveles 0 a 2).
    [Ad, Bd, Q, R] = modeloEuler(p);
    K = dlqr(Ad, Bd, Q, R);
end
