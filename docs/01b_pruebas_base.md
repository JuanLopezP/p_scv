# 01b. Pruebas de la competición: qué interviene y de dónde sale

Documento descriptivo. Para cada prueba se recoge en qué consiste, qué archivos intervienen, qué parámetros usa y de qué práctica viene cada cosa.

## 1. Elementos comunes

### 1.1. Cómo se ejecuta una prueba

Todas las pruebas se ejecutan desde `proyecto_scv.mlx` siguiendo la misma estructura:
- Primero se definen unos parámetros genéricos, comunes a todas las pruebas.
- Después, cada prueba tiene su propia sección con los parámetros que intervienen en sus resultados, la llamada a su simulación y, por último, sus resultados en gráficas.

En cada paso de tiempo `dt`, el simulador de la prueba llama al controlador, que calcula las entradas `u = [Fx; delta]`, y la planta `pasoDinamico` devuelve el estado siguiente:


```
proyecto_scv.mlx  →  simularEx  →  controlador(es)  →  u = [Fx; delta]  →  pasoDinamico  →  z siguiente
```

### 1.2. Parámetros comunes del vehículo

Vienen de la P2 [2] y los usan todas las pruebas, porque todas usan `pasoDinamico`. Su significado físico está en `01_analisis_planta.md` §2.4.

Se sitúan en la parte superior porque son comunes a todas las pruebas y, por tanto, deben estar disponibles y fijos en todas las llamadas a las funciones. De esta forma, cualquier modificación básica del modelo general se hace desde un único sitio y se aplica a todas las pruebas. Esto incluye los parámetros de forma y aerodinámica del vehículo, sus actuadores (motor y frenos), los neumáticos y su dinámica lateral.

Aunque una prueba vaya en línea recta, como E1, los parámetros del neumático también le afectan: `pasoDinamico` limita la fuerza longitudinal al agarre disponible, `Fx_max = mu_d·Fzd + mu_t·Fzt`.

### 1.3. Modificaciones comunes a todas las pruebas

| Qué se ha cambiado | Por qué |
|---|---|
| Cada función está en su propio `.m` y el Live Script solo da parámetros, llama a los simuladores y dibuja | En las prácticas todo estaba dentro de un `.mlx`. Separado, una misma función (p. ej. `pasoDinamico`) la usan todas las pruebas sin copias |
| `pasoDinamico` es la planta de todas las pruebas, también de E1 | Así todas las pruebas usan el mismo vehículo. La planta de la P1 (`pasoLongitudinal`) ya no se usa |
| El PI de velocidad se llama `controlVelocidadSimple` en todas las pruebas, con anti-windup | En la P1 y la P2 se llamaba `controlLongitudinal`, pero en la P3 ese nombre es el ACC. Dos `.m` no pueden llamarse igual |
| `controlLateral` es un selector: `p.elegir_modelo` = 1 PP, 2 Stanley, 3 LQR, 4 MPC | Permite cambiar de controlador lateral en E3 y E5 sin tocar los simuladores |

---

## 2. E1 · Aceleración y frenada

### 2.1. En qué consiste

La prueba consiste en un tramo de aceleración, desde parado hasta una velocidad objetivo (`ctrl.v_cru`), seguido de una frenada fuerte para detener el vehículo antes de la línea límite `p.x_box`. El tiempo se mide al cruzar la línea de cronometraje `p.x_meta`.

### 2.2. Qué interviene

```
simularE1  →  controlVelocidadSimple  →  u = [Fx; 0]  →  pasoDinamico
```

### 2.3. Parámetros

| Parámetro | Valor | Origen | Para qué sirve |
|---|---|---|---|
| `p.x_meta` | 75 m | P1 | Línea de cronometraje |
| `p.x_box` | 100 m | P1 | Final de la caja de frenada. El coche debe parar antes |
| `ctrl.v_cru` | 25 m/s | P1 | Velocidad objetivo del tramo de aceleración |
| `ctrl.x_fren` | 78 m | P1 | Posición a la que la consigna pasa a 0 y empieza la frenada |
| `ctrl.Kp` | 800 N/(m/s) | P1 | Ganancia proporcional del PI |
| `ctrl.Ki` | 200 N/m | P1 | Ganancia integral del PI |
| `z0` | [0; 0; 0; 0; 0; 0] | Propio | Coche parado en el origen. Tiene 6 estados porque usa `pasoDinamico` |
| `dt` | 0,005 s | P1 | Paso de integración |
| `Tmax` | 20 s | P1 | Tiempo máximo de simulación |

### 2.4. Funciones

| Función | Origen | Qué hace |
|---|---|---|
| `simularE1` | P1 | Bucle de la prueba: pone la consigna (`v_cru` o 0), llama al PI y a la planta y guarda el tiempo al cruzar `x_meta` |
| `controlVelocidadSimple` | P1 (`controlLongitudinal`) | PI de velocidad con anti-windup que devuelve `Fx` limitada a los máximos de motor y freno |
| `pasoDinamico` | P2 | Planta: avanza el estado un paso |
| `animarE1` | Propio | Animación de la prueba |

### 2.5. Modificaciones respecto a la base de la asignatura

| Elemento | Qué se ha cambiado | Por qué |
|---|---|---|
| `simularE1` | Usa `pasoDinamico` con `u = [Fx; 0]`. La velocidad pasa de `z(2)` a `z(4)` | Para que E1 use la misma planta que el resto de pruebas |
| `z0` | De 2 estados `[x; vx]` a 6 | Es el estado que espera `pasoDinamico` |
| `controlVelocidadSimple` | Nuevo nombre, anti-windup y límites `Fx_drive_max` / `Fx_brake_max` | El anti-windup evita que la integral se cargue con el motor a tope y que el coche se pase en la frenada. Los límites de la P1 (`Fx_trac_max`, `Fx_fren_max`) ya no existen en `p` |
| `pasoDinamico` | Sin cambios | Con `delta = 0` se comporta como la planta longitudinal de la P1 |

---

## 3. E2 · Skidpad

### 3.1. En qué consiste

El coche da vueltas a un círculo con el volante fijo, $\delta = \arctan(L/R)$, a velocidad constante (`ctrl.v_skid`). Se simula dos veces, con el modelo cinemático y con el dinámico, y se comparan las trayectorias. Se mide el tiempo de la 2.ª vuelta y si el coche se sale del carril de 3 m. Con el dinámico el radio se abre por el subviraje (ver `01_analisis_planta.md` §4.2).

### 3.2. Qué interviene

```
simularE2  →  controlVelocidadSimple  →  u = [Fx; delta fijo]  →  pasoCinematico / pasoDinamico
```

### 3.3. Parámetros

| Parámetro | Valor | Origen | Para qué sirve |
|---|---|---|---|
| `ctrl.v_skid` | 5 m/s | P2 | Velocidad constante de la prueba |
| `ctrl.Kp` | 800 N/(m/s) | P2 | Ganancia proporcional del PI |
| `ctrl.Ki` | 200 N/m | P2 | Ganancia integral del PI |
| `geom.R_in` | 15,25/2 m | P2 | Radio interior (conos azules) |
| `geom.R_out` | R_in + 3 m | P2 | Radio exterior (conos amarillos) |
| `geom.R` | (R_in + R_out)/2 | P2 | Radio de la línea central (≈ 9,1 m). Con él se calcula $\delta$ |
| `z0` | [0; −R; 0; v_skid; 0; 0] | P2 | Empieza sobre la línea central y ya a la velocidad de la prueba |
| `dt` | 0,002 s | P2 | Paso de integración |
| `Tmax` | ≈ 2,5 vueltas | P2 | Tiempo para completar la 2.ª vuelta, que es la cronometrada |

### 3.4. Funciones

| Función | Origen | Qué hace |
|---|---|---|
| `simularE2` | P2 | Bucle de la prueba con $\delta$ fijo. Recibe la planta como argumento (`modelo`), calcula los tiempos de vuelta y si sale del carril |
| `controlVelocidadSimple` | P2 (`controlLongitudinal`) | PI que mantiene `v_skid` |
| `pasoCinematico` | P2 | Planta cinemática (sin deriva) |
| `pasoDinamico` | P2 | Planta dinámica (con deriva) |
| `informarVueltas` | P2 | Escribe en consola el tiempo de la 2.ª vuelta y si sale del carril |
| `animarE2` | Propio | Animación de la prueba |

### 3.5. Modificaciones respecto a la base de la asignatura

| Elemento | Qué se ha cambiado | Por qué |
|---|---|---|
| `simularE2` | Solo el nombre del PI (`controlVelocidadSimple`) | Ver §1.3 |
| `controlVelocidadSimple` | Igual que en E1 | Ver §2.5 |
| `pasoCinematico`, `pasoDinamico`, `informarVueltas` | Sin cambios | Se copian de la P2 |
| Gráficas en el Live Script | Las 4 gráficas de la P2 (trayectoria, r, a_y y ángulos de deriva) pasan de una figura con 4 subgráficas a 4 figuras separadas. Se añaden la animación (`animarE2`) y el radio medido de cada modelo con el % de subviraje en consola | Cada gráfica se ve más grande y el subviraje queda con un número (cuánto más radio traza el dinámico) |

---

## 4. E3 · Autocross

### 4.1. En qué consiste

El coche da una vuelta completa a un circuito cerrado de 3 m de ancho (`generarPista`), con el control lateral siguiendo la línea central y un PI de velocidad. La simulación termina al volver al punto de salida. Se mide el error lateral respecto a la línea central (`errorLateral`). Es la prueba sobre la que se comparan los controladores laterales de este proyecto.

### 4.2. Qué interviene

```
generarPista  →  simularE3  →  controlLateral (PP | Stanley | LQR | MPC)  →  delta ┐
                               controlVelocidadSimple (PI)                 →  Fx    ┴→  pasoDinamico
                               errorLateral (métrica)
```

### 4.3. Parámetros

| Parámetro | Valor | Origen | Para qué sirve |
|---|---|---|---|
| `ancho` | 3,0 m | P4 | Ancho de la pista (distancia entre conos) |
| `p.v_set` | 7 m/s | Propio (P4: 8) | Velocidad objetivo del PI. En los ensayos se barre entre 7 y 10 m/s |
| `p.Ld0` | 2 m | P4 | Distancia de anticipación de base del Pure Pursuit |
| `p.kLd` | 0,3 s | P4 | Cuánto crece la anticipación con la velocidad: $L_d = L_{d0} + k_{Ld}\,v_x$ |
| `p.delta_max` | 0,5 rad (≈ 29°) | P4 | Tope del volante en todos los controladores |
| `p.k_st`, `p.ks_st` | 5, 1 m/s | Propio | Ganancias de Stanley |
| `p.elegir_modelo` | 1–4 | Propio | Controlador lateral que usa el selector |
| `p.lqr.R` | $1/\delta_{max}^2$ | Propio | Peso del volante en el LQR (regla de Bryson) |
| `p.usar_perfil` | true / false | Propio | `true`: el mlx llama a `simularE3_perfil` y la consigna sale del perfil de velocidad. `false`: `simularE3` con `p.v_set` constante |
| `p.perfil` | `eta`, `v_max`, `a_fren`, `t_ant` | Propio | Ajustes del perfil de velocidad (ver `04d`) |
| `p.Kp_v` | 800 N/(m/s) | P4 | Ganancia proporcional del PI |
| `p.Ki_v` | 200 N/m | P4 | Ganancia integral del PI |
| `z0` | inicio de pista, v_set/2 | P4 | Sale sobre la línea central, orientado con la pista y a media velocidad |
| `dt` | 0,002 s | P4 | Paso de integración (`p.dt`) |

### 4.4. Funciones

| Función | Origen | Qué hace |
|---|---|---|
| `simularE3` | P4 | Bucle de la prueba: control lateral, PI, planta y error lateral hasta completar la vuelta |
| `simularE3_perfil` | Propio (copia de `simularE3`) | Igual que `simularE3`, pero la consigna del PI sale de `velocidadPerfil` |
| `perfilVelocidad`, `velocidadPerfil` | Propio | Calculan el perfil antes de correr y dan la consigna en cada paso (ver `04d`) |
| `controlLateral` | Propio (en la P4 era el Pure Pursuit) | Selector del controlador lateral |
| `controlLateralPP` | P4 (Pure Pursuit, propio) | Pure Pursuit de la P4 sin cambios, con `buscarPuntoAdelante` |
| `controlVelocidadSimple` | P4 | PI de velocidad |
| `generarPista` | P4 | Genera la línea central y los conos del circuito |
| `errorLateral` | P4 | Distancia con signo del CG a la línea central (> 0 a la izquierda) |
| `pasoDinamico` | P2 | Planta |
| `animarE3` | Propio | Animación de la prueba |

Los controladores Stanley, LQR y MPC y sus funciones auxiliares están descritos en `04a`, `04b` y `04c`.

### 4.5. Modificaciones respecto a la base de la asignatura

| Elemento | Qué se ha cambiado | Por qué |
|---|---|---|
| `controlLateral` | Pasa a ser un selector. El Pure Pursuit se mueve a `controlLateralPP` sin cambios | Para comparar los cuatro controladores con el mismo simulador |
| Funciones de la P4 | `errorLateral` devuelve además el rumbo del tramo (`tang`). `generarPista` y `buscarPuntoAdelante` sin cambios | Stanley necesita el rumbo de la pista |
| `controlVelocidadSimple` | La versión de la P4 tiene 5 entradas y lee `p.Kp_v`. La del proyecto tiene 6 (`ctrl`) y `simularE3` construye `ctrl` a partir de `p.Kp_v` y `p.Ki_v` | Un único PI para todas las pruebas (§1.3). ⚠ Si se usa el `simularE3` original de la P4, la llamada falla |
| `p.v_set` | 7 m/s en lugar de 8 | Punto de partida de los barridos de velocidad |
| Perfil de velocidad | Con `p.usar_perfil = true` el mlx usa `simularE3_perfil` en lugar de `simularE3` | `simularE3` no se toca: el perfil va en un simulador aparte (ver `04d`) |

---

## 5. E4 · ACC (seguimiento de un líder)

### 5.1. En qué consiste

El coche circula en recta detrás de un coche líder que acelera, va a velocidad constante y luego frena. El ACC debe ir a `p.v_set` cuando el líder está lejos y mantener la distancia deseada $d_0 + h\,v_x$ cuando lo alcanza, sin chocar. Se miden la velocidad, la separación real frente a la deseada y `Fx`.

### 5.2. Qué interviene

```
simularE4  →  liderVel (líder)
           →  controlLongitudinal (ACC)  →  u = [Fx; 0]  →  pasoDinamico
```

### 5.3. Parámetros

| Parámetro | Valor | Origen | Para qué sirve |
|---|---|---|---|
| `p.d0` | 6 m | P3 | Separación con los dos coches parados |
| `p.h` | 1,5 s | P3 | Tiempo de separación: la distancia deseada crece $h$ metros por cada m/s |
| `p.Kv` | 1,5 1/s | P3 | Ganancia del modo velocidad |
| `p.Kg` | 0,4 1/s² | P3 | Ganancia del modo distancia |
| `p.Kd` | 1,0 1/s | P3 | Ganancia sobre la velocidad relativa al líder |
| `p.jerk_max` | 2,5 m/s³ | P3 | Límite de variación de la aceleración (confort) |
| `p.v_set` | 15 m/s | Propio (P3: 25) | Velocidad de crucero cuando no hay líder cerca (ver §5.5) |
| `p.dt` | 0,002 s | P3 | Paso de integración |
| `esc.lead_X0` | 30 m | P3 | Posición inicial del líder |
| `esc.Tmax` | 30 s | Propio (P3: 22) | Tiempo de simulación |
| `z0` | [0; 0; 0; 0; 0; 0] | P3 | Ego parado en el origen |

### 5.4. Funciones

| Función | Origen | Qué hace |
|---|---|---|
| `simularE4` | P3 | Bucle de la prueba: mueve el líder, llama al ACC y a la planta y guarda separación real y deseada |
| `controlLongitudinal` | P3 | ACC: elige la aceleración más prudente entre el modo velocidad y el modo distancia y limita el jerk |
| `liderVel` | P3 | Perfil de velocidad del líder: acelera a 2,5 m/s² hasta 18 m/s, crucero hasta t = 14 s y frena a 3 m/s² hasta 8 m/s |
| `pasoDinamico` | P2 | Planta (con `delta = 0`) |
| `animarE4` | Propio | Animación de la prueba |

### 5.5. Modificaciones respecto a la base de la asignatura

| Elemento | Qué se ha cambiado | Por qué |
|---|---|---|
| `simularE4`, `controlLongitudinal`, `pasoDinamico` | Sin cambios | Se copian de la P3 |
| `liderVel` | Sin cambios en el código | Frena a una aceleración de -3 m/s² hasta quedarse a una velocidad de 8 m/s |
| `p.v_set` | 15 m/s en lugar de 25 | Con 25 m/s el coche va siempre pegado al líder (18 m/s). Con 15 m/s, mientras el líder va a 18 m/s el coche se queda en su velocidad haciendo crecer su separación y cuando el líder frena lo alcanza y pasa al modo distancia, frenándose también. Así la prueba enseña los dos modos |
| `esc.Tmax` | 30 s en lugar de 22 | Con 15 m/s el coche alcanza al líder más tarde. A los 22 s la separación aún está bajando (≈ 24 m frente a 21 m deseados) y hacia los 28 s ya se estabiliza (≈ 19 m frente a 18,5 m) |

---

## 6. E5 · Estimación de estado y frenado de emergencia

### 6.1. En qué consiste

Es el Autocross de E3, pero los controladores ya no reciben el estado real. Reciben el que estima un EKF a partir de un GPS ruidoso a 20 Hz y de una IMU. Además hay un obstáculo fijo sobre la línea central, al 90 % de la vuelta, y el frenado de emergencia debe parar el coche antes de chocar cuando el tiempo hasta la colisión (TTC) baja de 2 s.

### 6.2. Qué interviene

```
simularE5  →  sensores  →  estimadorEstado (EKF)  →  est
           →  controlLongitudinal (ACC sin líder)          →  Fx    ┐
           →  controlLateral (PP | Stanley | LQR | MPC)    →  delta ├→  pasoDinamico
           →  frenadoEmergencia (TTC)  →  Fx = −Fx_brake_max si dispara ┘
```

### 6.3. Parámetros

| Parámetro | Valor | Origen | Para qué sirve |
|---|---|---|---|
| `p.gps_sigma` | 0,5 m | P5 | Ruido del GPS |
| `p.acc_sigma` | 0,2 m/s² | P5 | Ruido del acelerómetro |
| `p.gyro_sigma` | 0,01 rad/s | P5 | Ruido del giróscopo |
| `p.gps_cada` | 25 | P5 | El GPS mide 1 de cada 25 pasos (20 Hz con `dt` = 2 ms) |
| `p.gps_corte` | [] | P5 | Intervalo sin GPS (túnel). Vacío = sin corte |
| `p.gyro_bias` | 0 | P5 | Sesgo del giróscopo |
| `p.Q` | diag([0,02 0,02 0,005 0,10]²) | P5 | Ruido de proceso del EKF (X, Y, ψ, vx) |
| `p.R` | diag([0,5 0,5]²) | P5 | Ruido de medida del EKF (GPS) |
| `p.ttc_umbral` | 2,0 s | P5 | TTC por debajo del cual se frena a fondo |
| `p.jerk_max` | 30 m/s³ | P5 | Límite de jerk del ACC en esta prueba |
| `p.v_set` | 8 m/s | P5 | Velocidad objetivo |
| `p.elegir_modelo` | 1–4 | Propio | Controlador lateral |
| `p.lqr.R` | $1000/\delta_{max}^2$ | Propio | Peso del volante del LQR con estado estimado: 1000 veces mayor que en E3 para que no persiga el ruido del GPS |
| `p.usar_perfil` | true / false | Propio | `true`: el mlx llama a `simularE5_perfil`, que consulta el perfil con la posición estimada por el EKF. `false`: `simularE5` con `p.v_set` |
| `p.perfil` | `eta` 0,7, `v_max` 11, `a_fren` 6, `t_ant` 0,6 | Propio | Ajustes más prudentes que en E3 por el ruido del GPS (ver `04d` §4) |
| `p.Ld0`, `p.kLd`, `p.delta_max` | 2 m, 0,3 s, 0,5 rad | P5 | Iguales que en E3 |
| `p.dt` | 0,002 s | P5 | Paso de integración |

### 6.4. Funciones

| Función | Origen | Qué hace |
|---|---|---|
| `simularE5` | P5 (allí `simularE4`) | Bucle de la prueba en el orden sensores → estimador → longitudinal → lateral → emergencia → planta |
| `simularE5_perfil` | Propio (copia de `simularE5`) | Igual que `simularE5`, pero la consigna sale del perfil de velocidad |
| `sensores` | P5 | Genera las medidas de GPS e IMU a partir del estado real |
| `estimadorEstado` | P5 (propio, hecho en clase) | EKF que estima `[X, Y, ψ, vx]`. `vy` se pone a 0 y `r` es la medida del giróscopo |
| `frenadoEmergencia` | P5 (propio, hecho en clase) | Calcula el TTC y, si baja del umbral, ordena frenar y lo mantiene (cerrojo) |
| `controlLongitudinal` | P3 | ACC, con el líder muy lejos para que actúe como control de velocidad |
| `controlLateral` | Propio | Selector, igual que en E3 |
| `pasoDinamico` | P2 | Planta (avanza el estado real) |
| `animarE5` | Propio | Animación de la prueba |

### 6.5. Modificaciones respecto a la base de la asignatura

| Elemento | Qué se ha cambiado | Por qué |
|---|---|---|
| `simularE5` | Nombre (en la P5 es `simularE4`), control lateral por el selector y más señales guardadas | `simularE4` ya es el ACC. Con `p.elegir_modelo = 1` el resultado es el mismo que en la P5 |
| `sensores`, `estimadorEstado`, `frenadoEmergencia` | Sin cambios de lógica | Se copian de la P5 |
| `p.lqr.R` | 1000 veces mayor que en E3 | Con el estado estimado y el peso de E3, el LQR reaccionaba al ruido del GPS y saturaba el volante (ver `05`) |
| Obstáculo (`idx_obs`) | Al 90 % de la vuelta en lugar del 14 % de la P5 | Así el coche recorre casi toda la pista antes de frenar y se ve mejor el comportamiento del EKF, con y sin perfil de velocidad (ver `05` §3) |
| Perfil de velocidad | Con `p.usar_perfil = true` el mlx usa `simularE5_perfil` en lugar de `simularE5` | Igual que en E3, el simulador original no se toca |

---

## Referencias

[1] Rodríguez Martínez, D. (2026). *P1. Dinámica Longitudinal del Vehículo*. Universidad de Málaga.

[2] Rodríguez Martínez, D. (2026). *P2. Dinámica Lateral del Vehículo*. Universidad de Málaga.

[3] Rodríguez Martínez, D. (2026). *P3. Diseño de controlador ACC*. Universidad de Málaga.

[4] Rodríguez Martínez, D. (2026). *P4. Seguimiento de Trayectoria*. Universidad de Málaga.

[5] Rodríguez Martínez, D. (2026). *P5. Estimación de estado y frenado de emergencia*. Universidad de Málaga.
