% SENSIBILIDADQR  Paso 1 del cierre: ¿qué pasa al tocar Q y R del LQR final?
% Ensayo E3 a 8 m/s (y 7 m/s), LQR final (nivel 4). Solo cambia p.lqr.Q y
% p.lqr.R antes de cada vuelta: controladores y simulador sin tocar.
%   Barrido A: R x {0.01, 0.1, 1, 10, 100}   (volante más barato <-> más caro)
%   Barrido B: peso de e_y x {0.1, 1, 10}     (importancia del error lateral)
%   Caso C   : sin peso en e_psi (q3 = 0)
% Salidas: figuras_QR/QR1_metricas.png, QR2_ey_8ms.png, QR3_delta_8ms.png,
%          figuras_QR/tabla_QR.md
% Ref.: Murray §2.5 y Fig. 2.4 (efecto de Q/R); Franklin §9.6.1 (Bryson).

if ~exist('p','var') || ~isfield(p,'Cad'), parametrosLQR; end
carpeta = 'figuras_QR';  if ~exist(carpeta,'dir'), mkdir(carpeta); end
[centro] = generarPista(3.0);
dir0  = atan2(centro(2,2)-centro(1,2), centro(2,1)-centro(1,1));
pista = prepararPista(centro, 5);
Q0 = diag([1/0.10^2, 1/1.0^2, 1/0.10^2, 1/1.0^2]);   R0 = 1/p.delta_max^2;

casos = {};                                   % {nombre, Q, R}
for fR = [0.01 0.1 1 10 100]
    casos(end+1,:) = {sprintf('R x %g', fR), Q0, fR*R0};
end
for fq = [0.1 10]
    Q = Q0;  Q(1,1) = fq*Q0(1,1);
    casos(end+1,:) = {sprintf('q_{ey} x %g', fq), Q, R0};
end
Q = Q0;  Q(3,3) = 0;  casos(end+1,:) = {'q_{e\psi} = 0', Q, R0};

vs = [7 8];
fid = fopen(fullfile(carpeta,'tabla_QR.md'),'w');
fprintf(fid,'| Caso | v [m/s] | K a v [k1 k2 k3 k4] | e medio [m] | e máx [m] | δ sat. [%%] | máx dδ/dt [rad/s] | rms dδ/dt [rad/s] |\n|---|---|---|---|---|---|---|---|\n');
Res = struct('n',{},'v',{},'emax',{},'emed',{},'dd',{},'ddrms',{},'h',{});
for ic = 1:size(casos,1)
  for v = vs
    q = p;  q.v_set = v;  q.elegir_modelo = 3;  q.lqr.nivel = 4;
    q.lqr.Q = casos{ic,2};  q.lqr.R = casos{ic,3};
    z0 = [centro(1,1); centro(1,2); dir0; 0.5*v; 0; 0];
    h  = simularE3_conDelta(z0, q, centro, q.dt);
    e = zeros(size(h.t));
    for k = 1:numel(h.t)
      est = struct('X',h.X(k),'Y',h.Y(k),'psi',h.psi(k),'vx',0,'vy',0,'r',0);
      xe = erroresSeguimiento(est, pista);  e(k) = xe(1);
    end
    h.e = e;  k2 = h.t > 2;
    dd = diff(h.delta(k2))/q.dt;
    [Ad,Bd] = modeloErrores(v, q, q.dt);  Kv = calcularLQR(Ad,Bd,casos{ic,2},casos{ic,3});
    r.n = casos{ic,1}; r.v = v; r.emax = max(abs(e(k2))); r.emed = mean(abs(e(k2)));
    r.dd = max(abs(dd)); r.ddrms = sqrt(mean(dd.^2)); r.h = h;
    sat = 100*mean(abs(h.delta(k2)) >= q.delta_max - 1e-9);
    Res(end+1) = r;
    fprintf('%-14s %d m/s | K=[%5.2f %5.3f %5.2f %5.3f] | e med %.4f | e máx %.4f | sat %4.1f %% | dd máx %6.1f | dd rms %5.2f\n', ...
        strrep(strrep(r.n,'{',''),'}',''), v, Kv, r.emed, r.emax, sat, r.dd, r.ddrms);
    fprintf(fid,'| %s | %d | [%.2f %.3f %.2f %.3f] | %.4f | %.4f | %.1f | %.1f | %.2f |\n', ...
        strrep(strrep(strrep(r.n,'{',''),'}',''),'\psi','ψ'), v, Kv, r.emed, r.emax, sat, r.dd, r.ddrms);
  end
end
fclose(fid);

% ---- QR1: barrido de R a 7 y 8 m/s (compromiso error <-> volante)
fR = [0.01 0.1 1 10 100];
f = figure('Color','w','Position',[50 50 1100 420]);
mk = {'-o','-s'};
for iv = 1:2
  sel = Res(arrayfun(@(r) r.v==vs(iv) && strncmp(r.n,'R x',3), Res));
  subplot(1,2,1); loglog(fR, [sel.emax], mk{iv}, 'LineWidth',1.3); hold on; grid on
  subplot(1,2,2); loglog(fR, [sel.ddrms], mk{iv}, 'LineWidth',1.3); hold on; grid on
end
subplot(1,2,1); xlabel('factor sobre R (Bryson = 1)'); ylabel('e_y máx [m]');
title('Error lateral máximo'); legend('7 m/s','8 m/s','Location','northwest');
subplot(1,2,2); xlabel('factor sobre R (Bryson = 1)'); ylabel('rms d\delta/dt [rad/s]');
title('Actividad del volante'); legend('7 m/s','8 m/s');
print(f, fullfile(carpeta,'QR1_metricas.png'), '-dpng','-r150');

% ---- QR2 / QR3: e_y y delta a 8 m/s para R x0.01, R x1, R x100 y q_epsi = 0
nom = {'R x 0.01','R x 1','R x 100','q_{e\psi} = 0'};
cl  = [0.85 0.33 0.10; 0 0.45 0.74; 0.47 0.67 0.19; 0.49 0.18 0.56];
for fig = 1:2
  f = figure('Color','w','Position',[50 50 1000 420]); hold on; grid on
  for i = 1:numel(nom)
    r = Res(arrayfun(@(x) x.v==8 && strcmp(x.n,nom{i}), Res));
    if fig == 1, y = r.h.e; else, y = r.h.delta; end
    plot(r.h.t, y, 'Color', cl(i,:), 'LineWidth', 1.1);
  end
  legend(nom,'Location','best'); xlabel('t [s]');
  if fig == 1
    ylabel('e_y [m]'); title('LQR final a 8 m/s: error lateral según Q y R');
    print(f, fullfile(carpeta,'QR2_ey_8ms.png'), '-dpng','-r150');
  else
    ylabel('\delta [rad]'); title('LQR final a 8 m/s: volante según Q y R');
    print(f, fullfile(carpeta,'QR3_delta_8ms.png'), '-dpng','-r150');
  end
end
