function av2_actConduccion(D, v_kmh, acel01, freno01, delta)
    T = av2_tema();
    f = min(max(v_kmh / D.vmax, 0), 1);
    a1 = D.a0 + (D.a1 - D.a0)*f;
    a = linspace(D.a0, min(a1, D.a0-0.01), 60)*pi/180;
    w = 0.06;
    set(D.prog, 'XData', [D.c(1)+(D.R+w/2)*cos(a), fliplr(D.c(1)+(D.R-w/2)*cos(a))], ...
                'YData', [D.c(2)+(D.R+w/2)*sin(a), fliplr(D.c(2)+(D.R-w/2)*sin(a))]);
    an = a1*pi/180;
    set(D.aguja, 'XData', D.c(1) + [0.05 0.33]*cos(an), 'YData', D.c(2) + [0.05 0.33]*sin(an));
    set(D.vtxt, 'String', sprintf('%.0f', v_kmh));
    acel01 = min(max(acel01, 0), 1);  freno01 = min(max(freno01, 0), 1);
    set(D.bAcel,  'YData', D.y0 + [0 0 acel01 acel01]*D.hb);
    set(D.bFreno, 'YData', D.y0 + [0 0 freno01 freno01]*D.hb);
    % volante: gira +delta (antihorario visto desde el piloto = giro a la izquierda)
    c = cos(delta);  s = sin(delta);
    for i = 1:numel(D.volBase)
        P = D.volBase{i};
        set(D.vol(i), 'XData', D.cv(1) + D.Rv*(c*P(1,:) - s*P(2,:)), ...
                      'YData', D.cv(2) + D.Rv*(s*P(1,:) + c*P(2,:)));
    end
    m = [0 0; 0.85 1.08];
    set(D.marca, 'XData', D.cv(1) + D.Rv*(c*m(1,:) - s*m(2,:)), 'YData', D.cv(2) + D.Rv*(s*m(1,:) + c*m(2,:)));
    set(D.dtxt, 'String', sprintf('\\delta = %+.1f°', delta*180/pi));
    fr = min(abs(delta)/D.dmax, 1);
    if fr > 0.98, col = T.peligro; elseif fr > 0.8, col = T.aviso; else, col = T.acento; end
    xe = mean(D.bx) - sign(delta)*fr*diff(D.bx)/2;   % delta > 0 (izquierda) -> barra hacia la izquierda
    set(D.bSat, 'XData', [mean(D.bx) xe xe mean(D.bx)], 'FaceColor', col);
end
