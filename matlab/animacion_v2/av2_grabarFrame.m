function g = av2_grabarFrame(g, repeticiones)
    if strcmp(g.modo, 'nada'), return; end
    if nargin < 2, repeticiones = 1; end
    fr = getframe(g.fig);
    im = fr.cdata;
    if isempty(g.tam)
        g.tam = 2*floor([size(im,1) size(im,2)]/2);        % H.264 exige dimensiones pares
    end
    im = ajustar(im, g.tam);
    for r = 1:repeticiones
        g.n = g.n + 1;
        if strcmp(g.modo, 'video')
            writeVideo(g.vw, im);
        else
            imwrite(im, fullfile(g.dir, sprintf('f%05d.png', g.n)));
        end
    end
end

function im = ajustar(im, tam)
% Recorta o rellena para que todos los fotogramas tengan el mismo tamaño.
    out = zeros(tam(1), tam(2), 3, 'uint8');
    h = min(tam(1), size(im,1));  w = min(tam(2), size(im,2));
    out(1:h, 1:w, :) = im(1:h, 1:w, :);
    im = out;
end
