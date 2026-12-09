function av2_actAviso(A, s, color)
    if isempty(s)
        set(A.fondo, 'Visible', 'off');  set(A.txt, 'String', '');
    else
        set(A.fondo, 'Visible', 'on', 'FaceColor', color);  set(A.txt, 'String', s);
    end
end
