function [delta, mem] = controlLateralStanley(est, path, p, mem)

    % Cosas que necesito con stantley:
    % - e => Distancia, con signo, entre el eje delantero y el punto del
    % path más cercano a él. 

    % - vx => Velocidad actual del coche. La idea es que a mayor velocidad
    % menor volante para corregir el mismo error.
    % - k => ganancia para defininir como de brusco actúa frente al error e
    
    % - Delta => ángulo de la 

    % X, Y = posicion del CG global
    % psi = rumbo, ángulo de guiñada
    % vx, vy = velocidades en eje del chasis

    %% 1) Estados que necesito
    X = est.X;  Y = est.Y;
    psi = est.psi;
    vx = est.vx; 

    %% 2) Marco el punto de referencia como el eje delantero
    % Diferencia con PP ya que el de referencia era el trasero desde el que
    % se trazaban los distintos arcos. 
    Xf = X + p.ld*cos(psi); % Coordenada X a la que añado una distancia ld en dirección del rumbo del coche descomponiendo
    Yf = Y + p.ld*sin(psi);

    %% 3) Error lateral con la función que usaba para PP y rumbo del punto más cercano.
    [e_y, psi_ref] = errorLateral(Xf, Yf, path);  

    %% 4) Error de rumbo, envuelto a [-pi, pi]
    % Misma restricción que añadía en el PP de la práctica
    e_psi = psi - psi_ref; 
    e_psi = atan2(sin(e_psi),cos(e_psi));

    %% 5) Ley de Stanley
    % En PP si el objetivo está a la izquierda se gira a la izquierda. 
    % Para stanley va a la inversa: si estoy o apunto a la izquierda giro a
    % la derecha. Por eso ambos errores llevan el signo negativo.
    d_rumbo = -e_psi;
    d_lat   = -atan(p.k_st*e_y / (p.ks_st + vx));
    delta   = d_rumbo + d_lat;

    %% 6) Saturación
    delta = max(min(delta, p.delta_max), -p.delta_max);

    % Funcionamiento de la saturación
    % min(delta,p.delta_max) hace que si delta se hace mayor que delta_max
    % entonces se toma el más bajo.
    % max() hace lo mismo pero para valores negativos, impide que baje por
    % debajo de -delta_max
   
end