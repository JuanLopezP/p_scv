function [e_ct, tang] = errorLateral(x, y, path) % ojo e>0 a la izq de la trayectoria
    d2 = (path(:,1)-x).^2 + (path(:,2)-y).^2;
    [~,i] = min(d2);  j = mod(i, size(path,1)) + 1;
    tang = atan2(path(j,2)-path(i,2), path(j,1)-path(i,1));
    dx = x-path(i,1); dy = y-path(i,2);
    e_ct = -sin(tang)*dx + cos(tang)*dy;
end

%He añadido una salida para usarlo para Stanley => tang

% d2 es un vector con N distancias (al cuadrado), una por cada punto del
% path, medidas desde (x,y). El min me da el indice i más cercano. 
% j es el punto siguiente a i en el path, salvo cuando i = N que devuelve 1
% pq la pista es cerrada. 