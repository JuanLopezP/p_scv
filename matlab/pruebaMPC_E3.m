% PRUEBAMPC_E3  E3 de 7 a 10 m/s con PP, Stanley, LQR con ff y MPC (sin y con restricciones).
% Saco error medio y máximo, tiempo de vuelta, a_y máx, % con volante saturado,
% máx d(delta)/dt (cada 2 ms y en ventanas de 50 ms, la justa para el MPC)
% y el tiempo de cálculo del MPC por llamada.

parametrosMPC;
[centro, cono_izq, cono_der] = generarPista(3.0);
dir0 = atan2(centro(2,2)-centro(1,2), centro(2,1)-centro(1,1));

%            nombre,               modelo, restricciones, agarre
metodos = {'PP',                    1, true,  false;
           'Stanley',               2, true,  false;
           'LQR con ff',            3, true,  false;
           'MPC sin restr',         4, false, false;
           'MPC con restr',         4, true,  false};
if ~exist('vs', 'var'), vs = [7 8 9 10]; end
if exist('con_agarre', 'var') && con_agarre
    metodos(end+1,:) = {'MPC + agarre', 4, true, true};
end

fprintf('%-14s %4s | %6s %6s | %6s | %5s | %5s | %7s %7s | %13s\n', 'metodo','v', ...
        'e_med','e_max','t_vta','ay[g]','sat%','dd 2ms','dd 50ms','t_calc ms m/M');
res = struct();
for im = 1:size(metodos,1)
    for v = vs
        q = p;  q.v_set = v;  q.elegir_modelo = metodos{im,2};
        q.lqr.usar_ff = true;
        q.mpc.restricciones = metodos{im,3};  q.mpc.usar_agarre = metodos{im,4};
        z0 = [centro(1,1); centro(1,2); dir0; 0.5*v; 0; 0];
        h  = simularE3_conTelemetria(z0, q, centro, q.dt);
        k  = h.t > 2;                                 % descarta el arranque
        sat  = 100*mean(abs(h.delta(k)) >= q.delta_max - 1e-9);
        ddel = max(abs(diff(h.delta(k))))/q.dt;
        d = h.delta(k);  nw = round(0.05/q.dt);
        ddw  = max(abs(d(1+nw:end) - d(1:end-nw)))/(nw*q.dt);
        tc = '';
        if isfield(h.mem, 'mpc')
            tc = sprintf('%5.2f / %5.2f', 1e3*mean(h.mem.mpc.t_calc), 1e3*max(h.mem.mpc.t_calc));
            if h.mem.mpc.n_fallos > 0, tc = [tc, sprintf(' (%d fallos)', h.mem.mpc.n_fallos)]; end
        end
        fprintf('%-14s %4.0f | %6.3f %6.3f | %6.1f | %5.2f | %5.1f | %7.1f %7.1f | %s\n', ...
            metodos{im,1}, v, mean(abs(h.ect(k))), max(abs(h.ect(k))), h.t(end), ...
            max(abs(h.ay(k)))/q.g, sat, ddel, ddw, tc);
        h.mem = [];                                   % no guardar la memoria
        res.(regexprep(metodos{im,1},'\W+','_')){v} = h;
    end
end

% Figura: error lateral y volante a la velocidad vfig
if ~exist('vfig', 'var'), vfig = vs(end); end
figure('Name', sprintf('E3 a %g m/s', vfig), 'Color', 'w');
nombres = fieldnames(res);
for i = 1:numel(nombres)
    h = res.(nombres{i}){vfig};
    subplot(2,1,1); hold on; plot(h.t, h.ect, 'LineWidth', 1.1);
    subplot(2,1,2); hold on; plot(h.t, h.delta, 'LineWidth', 1.1);
end
subplot(2,1,1); grid on; ylabel('e_y [m]'); legend(strrep(nombres,'_',' '));
title(sprintf('E3 a %g m/s', vfig));
subplot(2,1,2); grid on; ylabel('\delta [rad]'); xlabel('t [s]');