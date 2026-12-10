function av2_cerrarGrabador(g)
    if strcmp(g.modo, 'video')
        close(g.vw);
        fprintf('Vídeo guardado: %s (%d fotogramas)\n', g.archivo, g.n);
    end
end
