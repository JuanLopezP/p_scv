function [delta, mem] = controlLateralLQR_N1(est, path, p, mem)
% NIVEL 1 = Nivel 0 + errores medidos sobre la pista interpolada.
% Con prepararPista y erroresSeguimiento psi_ref ya no da saltos y de_psi = r - vx*kappa.
% Arregla el peine del volante. Sigue desviándose en curva porque la
% realimentación necesita error para fabricar el volante de la curva.
    if ~isfield(mem,'K')
        mem.K = gananciaLQR_Euler(p);
    end
    if ~isfield(mem,'pista'), mem.pista = prepararPista(path,5); end
    x = erroresSeguimiento(est, mem.pista);
    delta = -mem.K*x;
    delta = max(min(delta, p.delta_max), -p.delta_max);
end
