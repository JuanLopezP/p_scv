function g = av2_grabador(fig, archivo, fps)
% AV2_GRABADOR  Abre la salida de vídeo.
%   MATLAB: VideoWriter (incluido en MATLAB base, sin toolboxes). '.mp4' -> MPEG-4 (H.264),
%           '.avi' -> Motion JPEG. En Linux MATLAB no graba MP4: usa '.avi'.
%   Octave (sin VideoWriter): guarda los fotogramas como PNG en la carpeta <archivo>_frames/
%           para unirlos luego (p. ej. con ffmpeg).
    g.fig = fig;  g.modo = 'nada';  g.n = 0;  g.tam = [];
    if isempty(archivo), return; end
    [d, nombre, ext] = fileparts(archivo);
    if exist('VideoWriter', 'file') || exist('VideoWriter', 'class')
        if strcmpi(ext, '.avi'), perfil = 'Motion JPEG AVI'; else, perfil = 'MPEG-4'; end
        g.vw = VideoWriter(archivo, perfil);
        g.vw.FrameRate = fps;
        if strcmp(perfil, 'MPEG-4'), g.vw.Quality = 95; end
        open(g.vw);
        g.modo = 'video';
    else
        g.dir = fullfile(d, [nombre '_frames']);
        if ~exist(g.dir, 'dir'), mkdir(g.dir); end
        g.modo = 'png';
    end
    g.archivo = archivo;
end
