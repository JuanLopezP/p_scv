# Animaciones v2 de las pruebas (E1–E5)

Animaciones de las pruebas, pensadas para la presentación y para enseñar qué hace cada controlador. Desde el 10-12-2026 sustituyen a las anteriores (siguen en el historial de git). Las funciones `animarE1.m` … `animarE5.m` están en `matlab/`; esta carpeta (`matlab/animacion/`) tiene las piezas comunes `av2_*` y la añaden al path ellas solas. La carpeta `competicion/` no se ha tocado.

## Qué necesitas

- **Solo MATLAB base.** No hace falta ninguna toolbox ni add-on. El vídeo usa `VideoWriter`, que viene con MATLAB.
- En Windows, `.mp4` funciona directamente. (En Linux MATLAB no graba MP4: usa `.avi`).

## Cómo usarlas

Las entradas obligatorias son las mismas de siempre. Las llamadas antiguas de los .mlx también valen: `'seguir'`, `'paso'` y los argumentos posicionales se traducen solos (`av2_legado.m`); `'gif'` ya no existe (usa `'video'`). Justo después de cada simulación:

```matlab
animarE1(hist, p, ctrl)                                   % E1
animarE2(histDin, geom, p, 'histCin', histCin)            % E2
animarE3(hist, centro, cono_izq, cono_der, p)             % E3
animarE4(hist, p)                                         % E4
animarE5(hist, centro, cono_izq, cono_der, obst, p)       % E5
```

Opciones útiles (en cualquier prueba, como pares `'nombre', valor`):

| Opción | Qué hace |
|---|---|
| `'video', 'e3.mp4'` | Graba un vídeo (una pasada) y cierra la ventana |
| `'velocidad', 0.5` | Cámara lenta (1 = tiempo real) |
| `'camara', 'tv'` | `persecucion`, `tv`, `lateral`, `cenital` o `general` |
| `'foto', 12` | Guarda una imagen del instante t = 12 s (`'fotoArchivo'` para el nombre) |
| `'hud', false` | Sin paneles: imagen limpia (portada) |
| `'leyenda', false` | Quita el panel de leyenda (qué es cada color). Por defecto sale |
| `'resolucion', [1920 1080]` | Tamaño de ventana y vídeo. Por defecto 1280×720 |
| `'hist2', h2, 'nombres', {'LQR','PP'}` | Solo E3: segundo coche para comparar |

Para sacar todos los vídeos de la presentación de una vez: ejecuta `generarVideosPresentacion.m` (está en `matlab/`). Los deja en `matlab/videos/`.

## Qué se ve en cada una

- **Común:** monoplaza FS driverless (sin piloto, con LiDAR y cámara), ruedas que giran y delanteras que giran con δ, luz de freno, luces ASSI (amarillo intermitente conduciendo, azul al terminar o en emergencia), conos FS con su franja, estela en el suelo, velocímetro, barras de acelerador y freno, volante con δ y barra de saturación (se pone roja al llegar a `delta_max`).
- **E1:** coche ideal de referencia en verde (el mismo de `animarE1`), barra de posición en la recta, v(x) y Fx(t) frente a sus límites, avisos de meta y de parada dentro o fuera de la caja.
- **E2:** coche dinámico frente a cinemático, radio frente al carril, diagrama g-g y uso del agarre lateral de cada eje.
- **E3:** error lateral en vivo, mapa de la pista, diagrama g-g y comparación de dos controladores.
- **E4:** líder y ego en carretera, cinta de separación con el color de tu política de distancia (verde, naranja o rojo), velocidades y separación real frente a la deseada.
- **E5:** coche real y coche estimado por el EKF a la vez, fijos GPS, barrera, TTC que ve el AEB frente al umbral y aviso de frenada de emergencia.

## Lo que es solo visual (para no venderlo como resultado)

- La forma del coche, la vía y el tamaño de las ruedas. La batalla sí es la del modelo (`p.ld + p.lt`).
- La separación de los conos (los puntos de `generarPista` están a unos 0,9 m; se dibujan cada 3 m).
- La planta es plana: no hay balanceo ni cabeceo, así que el coche no se inclina.
- En E3, si `hist` no trae `delta` se estima con la cinemática. Usa `simularE3_conDelta` para ver el volante real.
- Las barras de freno y acelerador usan `hist.Fx` si existe. Si no existe, se estima a partir de la planta.
- El círculo del g-g es una referencia (μ·g). En la planta el límite real va por ejes.

## Si algo falla

- **La ventana no cabe en pantalla o el vídeo sale cortado:** baja `'resolucion'` (por ejemplo `[1024 576]`). Pasa con el escalado de Windows al 125 % o al 150 %.
- **Desde el .mlx no se mueve:** lánzala desde la Command Window, igual que las antiguas.
- **Va a saltos en pantalla:** es normal, porque mantiene el tiempo real saltando muestras. El vídeo siempre sale fluido.
