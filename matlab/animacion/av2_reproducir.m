function av2_reproducir(fig, t, S, fn, op)
% AV2_REPRODUCIR  Bucle común de todas las animaciones v2.
%   fn(S, k, dtSim) dibuja el instante k y devuelve S (estado de cámara, etc.).
%   - Sin vídeo: tiempo real de verdad (salta muestras si el ordenador va lento),
%     multiplicado por op.velocidad (0.5 = cámara lenta, 2 = doble).
%   - Con vídeo: un fotograma cada op.velocidad/op.fps segundos simulados (fluido siempre).
%   - Con op.foto = t: dibuja solo ese instante y guarda op.fotoArchivo (PNG).
    N = numel(t);  dt = t(2) - t(1);
    if isfield(op, 'hud') && ~op.hud                  % sin paneles: se sacan fuera de la ventana
        todos = findobj(fig, 'Type', 'axes');
        for a = todos(:)'
            if ~any(strcmp(get(a, 'Tag'), {'av2_cielo', 'av2_escena'}))
                set(a, 'Position', get(a, 'Position') + [5 0 0 0]);
            end
        end
    end
    idx = @(ts) min(N, max(1, round((ts - t(1))/dt) + 1));

    if ~isempty(op.foto)
        S = fn(S, idx(op.foto), 10);  drawnow;            %#ok<NASGU>
        fr = getframe(fig);
        imwrite(fr.cdata, op.fotoArchivo);
        fprintf('Foto guardada: %s (t = %.2f s)\n', op.fotoArchivo, op.foto);
        return
    end

    if ~isempty(op.video)
        g = av2_grabador(fig, op.video, op.fps);
        tf = t(1):op.velocidad/op.fps:t(end);
        ks = idx(tf);  if ks(end) ~= N, ks(end+1) = N; end
        kp = ks(1);
        for k = ks
            S = fn(S, k, (k - kp)*dt);  kp = k;
            drawnow;
            g = av2_grabarFrame(g);
        end
        g = av2_grabarFrame(g, round(1.5*op.fps));       % 1.5 s quieto al final
        av2_cerrarGrabador(g);
        if op.cerrarAlGrabar && ishandle(fig), close(fig); end
        return
    end

    seguir = true;
    while seguir
        reloj = tic;  kp = 1;
        S = fn(S, 1, 0);  drawnow;
        while true
            if ~ishandle(fig), return; end
            k = idx(t(1) + toc(reloj)*op.velocidad);
            S = fn(S, k, (k - kp)*dt);  kp = k;
            drawnow;
            if k >= N, break; end
        end
        seguir = op.bucle && ishandle(fig);
        if seguir, pause(1.5); end
    end
end
