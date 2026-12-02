function [delta, mem] = controlLateral(est, path, p, mem)
% Selector del controlador lateral. Caso 3: LQR por niveles (p.lqr.nivel).
    if p.elegir_modelo == 1
        [delta, mem] = controlLateralPP(est, path, p, mem);
    elseif p.elegir_modelo == 2
        [delta, mem] = controlLateralStanley(est, path, p, mem);
    elseif p.elegir_modelo == 3
        [delta, mem] = controlLateralLQR_niveles(est, path, p, mem);
    elseif p.elegir_modelo == 4
        [delta, mem] = controlLateralMPC(est, path, p, mem);
    else
        error('Método lateral no válido o no elegido')
    end 
end
