[centro,~,~] = generarPista(3.0);
dir0 = atan2(centro(2,2)-centro(1,2), centro(2,1)-centro(1,1));
vs = [7 8 9 10];
figure;
for v = vs
    q = p;  q.v_set = v;  q.elegir_modelo = 2;      % 2 = Stanley
    z0 = [centro(1,1); centro(1,2); dir0; 0.5*v; 0; 0];
    h = simularE3_conDelta(z0, q, centro, q.dt);
    subplot(2,1,1); hold on; grid on
    plot(h.t, h.ect, 'DisplayName', sprintf('%d m/s', v));
    subplot(2,1,2); hold on; grid on
    plot(h.t, h.delta, 'DisplayName', sprintf('%d m/s', v));
end
subplot(2,1,1); ylabel('e_y [m]'); legend('Location','best');
title('Stanley: error lateral y volante a varias velocidades')
subplot(2,1,2); ylabel('\delta [rad]'); xlabel('t [s]');
yline( q.delta_max, 'k--', 'tope', 'HandleVisibility','off');
yline(-q.delta_max, 'k--', 'HandleVisibility','off');
exportgraphics(gcf, '../docs/figuras/ST_ey_delta_vs_v.png', 'Resolution', 150);