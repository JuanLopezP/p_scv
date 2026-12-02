% PRUEBANIVEL2_PREDICCION  Comprueba matricesPrediccion:
%  (a) la predicción condensada X = Phi x0 + Gam U + Lam W coincide con
%      aplicar el modelo paso a paso (debe dar ~1e-12: es la MISMA cuenta);
%  (b) cuánto se parece esa predicción a la planta pasoDinamico en lazo
%      abierto (aquí sí hay diferencia: el modelo es lineal y vx constante).

parametrosMPC;
Ts = 0.05;  N = 20;  v = 8;
[Ad, Bd, Ed] = modeloErrores(v, p, Ts);
[Phi, Gam, Lam] = matricesPrediccion(Ad, Bd, Ed, N);

% ---- (a) condensada frente a paso a paso
x0 = [0.2; 0.1; 0.05; -0.1];
U  = 0.05*sin(2*pi*(0:N-1)'/N);
W  = v*0.02*ones(N,1);                         % curva de R = 50 m
X  = Phi*x0 + Gam*U + Lam*W;
x = x0;  Xpp = zeros(4*N,1);
for i = 1:N
    x = Ad*x + Bd*U(i) + Ed*W(i);
    Xpp((i-1)*4 + (1:4)) = x;
end
fprintf('(a) max |condensada - paso a paso| = %.2e\n', max(abs(X - Xpp)));

% ---- (b) predicción frente a la planta, en RECTA (kappa = 0, W = 0)
% Estado inicial: coche 0,2 m a la izquierda de la recta Y = 0, rumbo 0.
for amp = [0.02 0.1]
    U  = amp*sin(2*pi*(0:N-1)'/N);
    X  = Phi*[0.2; 0; 0; 0] + Gam*U;           % predicción del MPC
    z  = [0; 0.2; 0; v; 0; 0];  nT = round(Ts/p.dt);
    ey = zeros(N,1);
    for i = 1:N
        for k = 1:nT, z = pasoDinamico(z, [0; U(i)], p, p.dt); end
        ey(i) = z(2);                          % en recta Y = 0: e_y = Y
    end
    fprintf('(b) amp %.2f rad: e_y final  modelo %.3f m | planta %.3f m | max|dif| %.3f m\n', ...
        amp, X(end-3), ey(end), max(abs(X(1:4:end) - ey)));
end
% Nota: en (b) la planta pierde vx (no se aplica Fx) y el modelo la supone
% constante. Esa diferencia es una hipótesis del modelo interno, no un error.