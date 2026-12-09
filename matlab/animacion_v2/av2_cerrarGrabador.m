function av2_cerrarGrabador(g)
    switch g.modo
        case 'video'
            close(g.vw);
            fprintf('Vídeo guardado: %s (%d fotogramas)\n', g.archivo, g.n);
        case 'png'
            fprintf('Fotogramas guardados en %s (%d). Para unirlos:\n  ffmpeg -framerate 30 -i %s/f%%05d.png -pix_fmt yuv420p %s\n', ...
                    g.dir, g.n, g.dir, g.archivo);
    end
end
