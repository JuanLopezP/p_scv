function g = av2_grabador(fig, archivo, fps)
% AV2_GRABADOR  Abre la salida de vídeo.
%   MATLAB: VideoWriter (incluido en MATLAB base, sin toolboxes). '.mp4' -> MPEG-4 (H.264),
%           '.avi' -> Motion JPEG. En Linux MATLAB no graba MP4: usa '.avi'.
    g.fig = fig;  g.modo = 'nada';  g.n = 0;  g.tam = [];
    if isempty(archivo), return; end
    [~, ~, ext] = fileparts(archivo);
    if strcmpi(ext, '.avi'), perfil = 'Motion JPEG AVI'; else, perfil = 'MPEG-4'; end
    g.vw = VideoWriter(archivo, perfil);
    g.vw.FrameRate = fps;
    if strcmp(perfil, 'MPEG-4'), g.vw.Quality = 95; end
    open(g.vw);
    g.modo = 'video';
    g.archivo = archivo;
end
