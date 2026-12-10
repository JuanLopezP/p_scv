function [H, f, Ain, bin, info] = construirQP_MPC(pred, x0, W, Xref, Uref, u_prev, pes, lim)
% CONSTRUIRQP_MPC  Escribe el problema del MPC como un QP.
%   [H, f, Ain, bin, info] = construirQP_MPC(pred, x0, W, Xref, Uref, u_prev, pes, lim)
% Forma:  min 0.5 z'Hz + f'z  con  Ain*z <= bin   (z = volantes del horizonte)
% Coste: error frente al equilibrio de curva (Q, y P al final), volante frente
% al de equilibrio (R) y cambios de volante entre pasos (S).
% Sustituyo X = Phi x0 + Gam U + Lam W y me queda:
%    H = 2 (Gam' Qb Gam + R I + S D'D)
%    f = 2 (Gam' Qb e - R Uref - S D' c)
% Restricciones (si lim.restricciones):
%    |delta| <= dmax  y  |cambio de delta| <= ddmax*Ts
%    Opcional (lim.usar_agarre): |vx*r| <= aymax + eps. Es blanda (holgura eps)
%    para que el QP no sea infactible si la curva pide más agarre del que hay.

    N  = numel(Uref);
    n  = size(pred.Phi, 2);
    Qb = kron(eye(N), pes.Q);
    Qb(end-n+1:end, end-n+1:end) = pes.P;          % coste terminal

    D = eye(N) - diag(ones(N-1,1), -1);            % (D*U)_i = u_i - u_{i-1}
    c = [u_prev; zeros(N-1,1)];

    e = pred.Phi*x0 + pred.Lam*W - Xref;
    G = pred.Gam;

    H = 2*(G.'*Qb*G + pes.R*eye(N) + pes.S*(D.'*D));
    f = 2*(G.'*Qb*e - pes.R*Uref - pes.S*(D.'*c));

    Ain = zeros(0, N);  bin = zeros(0, 1);
    if lim.restricciones
        dd = lim.ddmax * lim.Ts;
        Ain = [ eye(N);  -eye(N);   D;          -D        ];
        bin = [ lim.dmax*ones(N,1);  lim.dmax*ones(N,1);  dd + c;  dd - c ];
    end

    info.nvar = N;
    if lim.restricciones && lim.usar_agarre
        % r_i = de_psi_i + vx*kappa_i
        Cr   = kron(eye(N), [0 0 0 1]);
        r0   = Cr*(pred.Phi*x0 + pred.Lam*W) + lim.vx*lim.kap_fut;   % parte libre
        Rg   = Cr*G;                                                  % parte que mueve U
        % |vx (r0 + Rg U)| <= aymax + eps
        Ain = [Ain, zeros(size(Ain,1),1);
               lim.vx*Rg, -ones(N,1);
              -lim.vx*Rg, -ones(N,1);
               zeros(1,N), -1];                                       % eps >= 0
        bin = [bin;
               lim.aymax - lim.vx*r0;
               lim.aymax + lim.vx*r0;
               0];
        H = blkdiag(H, 2*pes.rho);
        f = [f; 0];
        info.nvar = N + 1;
    end
    H = (H + H.')/2;                                % fuerzo simetría (redondeo)
end