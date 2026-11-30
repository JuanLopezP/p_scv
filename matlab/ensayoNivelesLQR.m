% ENSAYONIVELESLQR  Reproduce, en orden, todos los niveles del LQR en E3 y
% guarda figuras y tabla para la memoria. No modifica ningún controlador:
% solo cambia p.elegir_modelo y p.lqr.nivel antes de cada simulación.
%
% Salidas (carpeta 'figuras_niveles'):
%   N<k>_7ms.png              e_y(t) y delta(t) de cada nivel a 7 m/s
%   zoom_delta_N0_N1_N2.png   detalle de 1 s del volante (el "peine")
%   comparativa_ey_7ms.png    error lateral real de PP, Stanley y niveles 0-2
%   tabla_niveles.md          tabla de métricas a 7, 8, 9 y 10 m/s
%
% Requisitos: p del livescript (o parametrosLQR), pasoDinamico,
% simularE3_conDelta, generarPista, controladores PP/Stanley y los .m del LQR.

if ~exist('p','var') || ~isfield(p,'Cad'), parametrosLQR; end
carpeta = 'figuras_niveles';  if ~exist(carpeta,'dir'), mkdir(carpeta); end
[centro] = generarPista(3.0);
dir0  = atan2(centro(2,2)-centro(1,2), centro(2,1)-centro(1,1));
pista = prepararPista(centro, 5);        % solo para medir el error "real"

% {nombre, elegir_modelo, nivel LQR}
casos = {'PP',1,NaN; 'Stanley',2,NaN; 'LQR N0',3,0; 'LQR N1',3,1; ...
         'LQR N2',3,2; 'LQR N3',3,3; 'LQR N4',3,4};
vs = [7 8 9 10];
R = struct();

fid = fopen(fullfile(carpeta,'tabla_niveles.md'),'w');
fprintf(fid,'| Caso | v [m/s] | e medio / máx (errorLateral) [m] | e máx real [m] | t vuelta [s] | a_y máx [g] | delta sat. [%%] | máx dδ/dt [rad/s] |\n');
fprintf(fid,'|---|---|---|---|---|---|---|---|\n');
for ic = 1:size(casos,1)
  for v = vs
    q = p;  q.v_set = v;  q.elegir_modelo = casos{ic,2};
    if ~isnan(casos{ic,3}), q.lqr.nivel = casos{ic,3}; end
    z0 = [centro(1,1); centro(1,2); dir0; 0.5*v; 0; 0];
    h  = simularE3_conDelta(z0, q, centro, q.dt);
    % error "real": medido sobre la pista interpolada (sin el artefacto de errorLateral)
    e_real = zeros(size(h.t));
    for k = 1:numel(h.t)
      est = struct('X',h.X(k),'Y',h.Y(k),'psi',h.psi(k),'vx',0,'vy',0,'r',0);
      xe = erroresSeguimiento(est, pista);  e_real(k) = xe(1);
    end
    h.e_real = e_real;
    k2 = h.t > 2;                                   % descarta el arranque
    m.emed = mean(abs(h.ect(k2)));   m.emax = max(abs(h.ect(k2)));
    m.ereal = max(abs(e_real(k2)));  m.tv = h.t(end);
    m.ay = max(abs(h.ay(k2)))/q.g;
    m.sat = 100*mean(abs(h.delta(k2)) >= q.delta_max - 1e-9);
    m.dd = max(abs(diff(h.delta(k2))))/q.dt;
    fprintf('%-8s %2d m/s | %.3f / %.3f | real %.3f | %5.1f s | %.2f g | sat %4.1f %% | %6.1f rad/s\n', ...
            casos{ic,1}, v, m.emed, m.emax, m.ereal, m.tv, m.ay, m.sat, m.dd);
    fprintf(fid,'| %s | %d | %.3f / %.3f | %.3f | %.1f | %.2f | %.1f | %.1f |\n', ...
            casos{ic,1}, v, m.emed, m.emax, m.ereal, m.tv, m.ay, m.sat, m.dd);
    R.(strrep(casos{ic,1},' ','_')){v} = h;
  end
end
fclose(fid);

% ---- Figura por nivel a 7 m/s
for n = 0:4
  h = R.(sprintf('LQR_N%d',n)){7};
  figure('Color','w','Position',[100 100 800 500]);
  subplot(2,1,1); plot(h.t, h.ect, h.t, h.e_real, 'LineWidth', 1); grid on;
  ylabel('e_y [m]'); legend('errorLateral','real (interpolado)');
  title(sprintf('LQR nivel %d, E3 a 7 m/s', n));
  subplot(2,1,2); plot(h.t, h.delta, 'LineWidth', 1); grid on;
  ylabel('\delta [rad]'); xlabel('t [s]');
  print('-dpng','-r130', fullfile(carpeta, sprintf('N%d_7ms.png', n)));  close;
end

% ---- Zoom del volante: el "peine" del nivel 0 frente a 1 y 2
figure('Color','w','Position',[100 100 800 350]); hold on;
for n = 0:2
  h = R.(sprintf('LQR_N%d',n)){7};  plot(h.t, h.delta, 'LineWidth', 1.2);
end
xlim([3 4]); grid on; ylabel('\delta [rad]'); xlabel('t [s]');
legend('Nivel 0','Nivel 1','Nivel 2'); title('Detalle de 1 s del volante a 7 m/s');
print('-dpng','-r130', fullfile(carpeta,'zoom_delta_N0_N1_N2.png'));  close;

% ---- Comparativa de error real: PP, Stanley y niveles 0-2
figure('Color','w','Position',[100 100 800 400]); hold on;
nombres = {'PP','Stanley','LQR_N0','LQR_N1','LQR_N2'};
for i = 1:numel(nombres)
  h = R.(nombres{i}){7};  plot(h.t, h.e_real, 'LineWidth', 1.2);
end
grid on; ylabel('e_y real [m]'); xlabel('t [s]'); ylim([-0.1 0.7]);
legend(strrep(nombres,'_',' ')); title('Error lateral real, E3 a 7 m/s');
print('-dpng','-r130', fullfile(carpeta,'comparativa_ey_7ms.png'));  close;
