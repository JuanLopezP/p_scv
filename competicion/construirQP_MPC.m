function [H, f, Ain, bin, info] = construirQP_MPC(pred, x0, W, Xref, Uref, u_prev, pes, lim)
% CONSTRUIRQP_MPC  (Niveles 3 y 4) Escribe el problema del MPC como un QP:
%
%       min_z  0.5 z' H z + f' z      s.a.   Ain z <= bin
%
% (forma estándar de quadprog / qp).  z = U = [delta_0 ... delta_{N-1}]'
% y, si se activa el agarre (Nivel 5), z = [U; eps] con eps >= 0 holgura.
%
% COSTE (apuntes §5.3, con el equilibrio de curva de equilibrioCurva):
%   J = sum_{i=1}^{N-1} (x_i - xr_i)' Q (x_i - xr_i)  +  (x_N - xr_N)' P (x_N - xr_N)
%     + sum_{i=0}^{N-1} R (u_i - ur_i)^2  +  S (u_i - u_{i-1})^2      (u_{-1} = u_prev)
%     [+ rho * eps^2]
%
% Sustituyendo X = Phi x0 + Gam U + Lam W  (matricesPrediccion):
%   X - Xref = Gam U + e ,   e = Phi x0 + Lam W - Xref   (respuesta libre)
%   Diferencias: U - [u_prev; U(1:N-1)] = D U - c ,  c = [u_prev; 0; ...; 0]
%   J = (Gam U + e)' Qb (Gam U + e) + R |U - Uref|^2 + S |D U - c|^2
%   => H = 2 (Gam' Qb Gam + R I + S D'D)
%      f = 2 (Gam' Qb e - R Uref - S D' c)
%   (Qb = blkdiag(Q, ..., Q, P); el término constante no cambia el óptimo.)
%
% RESTRICCIONES (lim.*):
%   Nivel 4:  |u_i| <= dmax                     (tope de dirección)
%             |u_i - u_{i-1}| <= ddmax*Ts       (velocidad del actuador)
%   Nivel 5 (opcional, lim.usar_agarre):
%             |vx * r_i| <= aymax + eps ,  r_i = de_psi_i + vx*kappa_i
%             (agarre "aproximado" de los apuntes, BLANDA: la holgura eps
%             evita que el QP sea infactible cuando la curva pide más a_y
%             de la que hay; ver tema 3.3, diap. 14).

    N  = numel(Uref);
    n  = size(pred.Phi, 2);
    Qb = kron(eye(N), pes.Q);
    Qb(end-n+1:end, end-n+1:end) = pes.P;          % coste terminal

    D = eye(N) - diag(ones(N-1,1), -1);            % (D U)_i = u_i - u_{i-1}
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
        % r_i = (4ª componente de x_i) + vx*kappa_i ,  i = 1..N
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
    H = (H + H.')/2;                                % simetría numérica
end