function ajuste = adaptarPerfil(ajuste, e_med, o)
% ADAPTARPERFIL  Regla para la vuelta siguiente: más rápido si sobró margen, más lento si no.
%   ajuste = adaptarPerfil(ajuste, e_med, o)
%   ajuste.eta, ajuste.v_max : ajustes del perfil de la vuelta que acaba
%   e_med : error lateral medio que el coche ESTIMÓ respecto a su mapa en esa vuelta [m]
%   o     : p.vueltas (e_umbral, d_eta, d_vmax, eta_max, vmax_max)
% Uso el error ESTIMADO porque es lo único que el coche conoce (el real no lo sabe).
% Uso el medio y no el máximo: el máximo lo marcan los saltos del GPS (sigma = 0,5 m),
% no la velocidad, y con él la regla nunca se atrevería a subir.
% Es una regla sencilla por pasos, no un aprendizaje iterativo (ILC) propiamente dicho.
    if e_med < o.e_umbral
        ajuste.eta   = min(ajuste.eta   + o.d_eta,  o.eta_max);
        ajuste.v_max = min(ajuste.v_max + o.d_vmax, o.vmax_max);
    else
        ajuste.eta   = max(ajuste.eta   - o.d_eta,  0.5);
        ajuste.v_max = max(ajuste.v_max - o.d_vmax, 6);
    end
end
