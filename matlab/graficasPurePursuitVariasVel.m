[centro,~,~] = generarPista(3.0);
dir0 = atan2(centro(2,2)-centro(1,2), centro(2,1)-centro(1,1));
vs = [7 8 9 10];
figure; hold on; grid on
for v = vs
    q = p;  q.v_set = v;  q.elegir_modelo = 1;      % 1 = Pure Pursuit
    z0 = [centro(1,1); centro(1,2); dir0; 0.5*v; 0; 0];
    h = simularE3(z0, q, centro, q.dt);
    plot(h.t, h.ect, 'DisplayName', sprintf('%d m/s', v));
end
xlabel('t [s]'); ylabel('e_y [m]'); legend('Location','best');
title('Pure Pursuit: error lateral a varias velocidades')
exportgraphics(gcf, '../docs/figuras/PP_ey_vs_v.png', 'Resolution', 150);