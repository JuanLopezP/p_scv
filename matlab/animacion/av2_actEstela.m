function av2_actEstela(E, k)
    m = E.nCaras(min(k, numel(E.nCaras)));
    if m < 1
        set(E.h, 'Visible', 'off');
    else
        set(E.h, 'Faces', E.F(1:m,:), 'FaceVertexCData', E.C(1:m,:), 'Visible', 'on');
    end
end
