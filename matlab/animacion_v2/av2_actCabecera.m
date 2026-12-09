function av2_actCabecera(H, t, info)
    set(H.tiempo, 'String', sprintf('%6.2f s', t));
    if nargin > 2, set(H.info, 'String', info); end
end
