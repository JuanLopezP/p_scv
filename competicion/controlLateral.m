function [delta, mem] = controlLateral(est, path, p, mem)
% Selector del control lateral: 1 PP, 2 Stanley, 3 LQR (por niveles), 4 MPC.
        [delta, mem] = controlLateralMPC(est, path, p, mem);
end
