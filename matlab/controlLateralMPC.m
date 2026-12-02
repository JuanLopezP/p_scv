function [delta, mem] = controlLateralMPC(est, path, p, mem)
% CONTROLLATERALMPC  Control lateral predictivo (MPC lineal) con previsión de
% la curvatura y restricciones de volante. Misma interfaz que PP, Stanley y
% LQR: se llama desde el selector controlLateral (p.elegir_modelo = 4).
%
%   [delta, mem] = controlLateralMPC(est, path, p, mem)
%
% CICLO DEL MPC (Tema 3.3, diap. 13), cada Ts_mpc (no cada dt de la planta):
%   1) Medir:     x0 = [e_y, de_y, e_psi, de_psi]      (erroresSeguimiento)
%   2) Predecir:  X = Phi x0 + Gam U + Lam W            (modeloErrores + matricesPrediccion)
%                 con W = vx*kappa futuras              (previewCurvatura)
%   3) Optimizar: QP con coste cuadrático y |delta|, |d delta| acotados
%                                                        (construirQP_MPC + resolverQP)
%   4) Aplicar SOLO delta_0, mantenerlo hasta la siguiente llamada (ZOH) y
%      repetir con la medida nueva (horizonte deslizante).
%
% Entre dos llamadas (Ts_mpc / dt pasos de planta) se devuelve el mismo
% delta: así actúa un controlador digital y es la hipótesis ZOH con la que se
% discretiza el modelo interno.
%
% Parámetros (todos opcionales, en p.mpc; ver opcionesMPC al final):
%   Ts, N, Q, R, S, ddmax, restricciones, usar_preview, usar_agarre, aymax,
%   rho, solver, nSuav, dv
%
% Telemetría en mem.mpc: x, U (plan completo), t_calc (s por llamada),
% metodo y ok del solver, n_fallos.

    % ---- 0) Inicialización (una vez)
    if ~isfield(mem, 'mpc')
        o = opcionesMPC(p);
        mem.mpc.o      = o;
        mem.mpc.pista  = prepararPista(path, o.nSuav);
        mem.mpc.k      = 0;                         % contador de pasos de planta
        mem.mpc.nT     = max(1, round(o.Ts/p.dt));  % pasos de planta por llamada
        mem.mpc.delta  = 0;                         % volante aplicado (ZOH)
        mem.mpc.v_mod  = -inf;                      % vx con la que se hizo el modelo
        mem.mpc.t_calc = [];  mem.mpc.n_fallos = 0;
    end
    o = mem.mpc.o;

    if mod(mem.mpc.k, mem.mpc.nT) == 0
        tic;
        vx = max(est.vx, 1.0);                      % como vx_c de pasoDinamico

        % ---- 1) Medir
        x0 = erroresSeguimiento(est, mem.mpc.pista);

        % ---- 2) Modelo interno y predicción (se rehace si vx cambia > dv)
        if abs(vx - mem.mpc.v_mod) > o.dv
            [Ad, Bd, Ed, A, B, E] = modeloErrores(vx, p, o.Ts);
            [~, P] = calcularLQR(Ad, Bd, o.Q, o.R);     % coste terminal (LQR)
            [Phi, Gam, Lam] = matricesPrediccion(Ad, Bd, Ed, o.N);
            [xs, us] = equilibrioCurva(A, B, E, vx);
            mem.mpc.pred = struct('Phi',Phi,'Gam',Gam,'Lam',Lam);
            mem.mpc.P = P;  mem.mpc.xs = xs;  mem.mpc.us = us;
            mem.mpc.v_mod = vx;
        end
        % Curvatura futura kappa_0..kappa_N (se usa la vx real)
        [kap, ~, mem.mpc.pista] = previewCurvatura(mem.mpc.pista, est.X, est.Y, vx, o.Ts, o.N);
        if ~o.usar_preview, kap(:) = kap(1); end   % ensayo: MPC "ciego" a la curva que viene

        W    = vx * kap(1:o.N);                     % dpsi_ref_i = vx*kappa_i
        Xref = kron(kap(2:o.N+1), mem.mpc.xs);      % equilibrio de curva en x_1..x_N
        Uref = mem.mpc.us * kap(1:o.N);             % volante de equilibrio

        % ---- 3) Optimizar
        pes = struct('Q',o.Q,'P',mem.mpc.P,'R',o.R,'S',o.S,'rho',o.rho);
        lim = struct('restricciones',o.restricciones,'dmax',p.delta_max, ...
                     'ddmax',o.ddmax,'Ts',o.Ts,'usar_agarre',o.usar_agarre, ...
                     'aymax',o.aymax,'vx',vx,'kap_fut',kap(2:o.N+1));
        [H, f, Ain, bin] = construirQP_MPC(mem.mpc.pred, x0, W, Xref, Uref, ...
                                           mem.mpc.delta, pes, lim);
        solver = o.solver;  if ~o.restricciones, solver = 'sin_restricciones'; end
        [z, inf_qp] = resolverQP(H, f, Ain, bin, solver);

        % ---- 4) Aplicar solo el primero (y saturar por seguridad)
        mem.mpc.delta = max(min(z(1), p.delta_max), -p.delta_max);

        % Telemetría
        mem.mpc.x = x0;  mem.mpc.U = z(1:o.N);  mem.mpc.metodo = inf_qp.metodo;
        if ~inf_qp.ok, mem.mpc.n_fallos = mem.mpc.n_fallos + 1; end
        mem.mpc.t_calc(end+1) = toc;
    end
    mem.mpc.k = mem.mpc.k + 1;
    delta = mem.mpc.delta;
end

function o = opcionesMPC(p)
% Valores por defecto. Cualquiera se sustituye con p.mpc.<campo>.
    o.Ts  = 0.05;          % periodo del MPC [s] (25 pasos de planta con dt = 2 ms)
    o.N   = 20;            % horizonte: N*Ts = 1 s  (10 m a 10 m/s)
    % Pesos: los MISMOS que el LQR (Bryson), para comparar en igualdad
    o.Q   = diag([1/0.10^2, 1/1.0^2, 1/0.10^2, 1/1.0^2]);
    o.R   = 1/p.delta_max^2;
    o.S   = 1/(0.05)^2;    % suavidad: penaliza cambios de 0,05 rad entre llamadas
    o.ddmax = 3.0;         % velocidad máx. de giro de la dirección [rad/s] (HIPÓTESIS)
    o.restricciones = true;
    o.usar_preview  = true;            % false = supone kappa constante en el horizonte
    o.usar_agarre   = false;           % Nivel 5 (opcional)
    o.aymax = p.mu_d * p.g;            % a_y máx. aproximada [m/s^2]
    o.rho   = 1e4;                     % peso de la holgura del agarre
    o.solver = 'auto';
    o.nSuav  = 5;                      % suavizado de kappa (como el LQR)
    o.dv     = 0.1;                    % rehacer modelo si vx cambia más de dv [m/s]
    if isfield(p, 'mpc')
        c = fieldnames(p.mpc);
        for i = 1:numel(c), o.(c{i}) = p.mpc.(c{i}); end
    end
end