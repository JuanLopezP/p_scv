# Competición · Proyecto SCV

Versión de entrega para la competición. La carpeta contiene **solo** lo que hace falta para correr las pruebas E1–E5 con la configuración final del monoplaza. No hay animaciones, ensayos ni controladores alternativos: todo eso está en [`../matlab/`](../matlab/).

## 1. Configuración final del monoplaza

| Bloque | Qué se usa |
|---|---|
| Planta | `pasoDinamico`, la bicicleta dinámica de la P2, **sin cambios**: `z_next = pasoDinamico(z, u, p, dt)`, con `z = [X, Y, psi, vx, vy, r]` y `u = [Fx, delta]`. |
| Control lateral | **MPC**: modelo de bicicleta lineal en errores, previsión de curvatura, horizonte de 1 s (N = 20, Ts = 50 ms) y restricciones de volante (tope y velocidad de giro) resueltas con `quadprog`. La restricción de agarre está desactivada (`p.mpc.usar_agarre = false`). Se elige frente al LQR por volante más suave y límites de dirección dentro del QP, a cambio de más error máximo (ver `docs/05` §5). |
| Control longitudinal | PI con anti-windup en E1–E3 (`controlVelocidadSimple`) y ACC de la P3 en E4–E5 (`controlLongitudinal`). |
| Consigna de velocidad | **Perfil de velocidad** en E3 y E5. Se calcula una vez con la curvatura de la pista (`perfilVelocidad`) y se consulta en cada paso (`velocidadPerfil`). En E5 se consulta con la posición **estimada** por el EKF. |
| Estimación y seguridad (E5) | EKF con GPS + IMU (`sensores` + `estimadorEstado`) y frenado de emergencia por TTC (`frenadoEmergencia`), de la P5. |

Ajustes del perfil (se definen en el live script, en `p.perfil`):

| Prueba | `eta` | `v_max` [m/s] | `a_fren` [m/s²] | `t_ant` [s] | Motivo |
|---|---|---|---|---|---|
| E3 | 0,85 | 25 | 12 | 0,4 | Estado perfecto: ajustes al límite (ver `docs/04d` §4) |
| E5 | 0,70 | 11 | 6 | 0,6 | Más margen por el ruido del GPS/IMU |

Si `p.perfil` no existe, `perfilVelocidad` usa sus valores por defecto (0,85 / 16 / 6).

## 2. Cómo se ejecuta

1. En MATLAB, cambia la carpeta actual a `competicion/`. No hace falta añadir `matlab/` al path, la carpeta es autosuficiente.
2. Abre `competicion_scv.mlx` y ejecuta *Run All*, o prueba a prueba.

Requisitos: MATLAB + Optimization Toolbox (`quadprog`). Si no está instalada, `resolverQP` resuelve el MPC sin restricciones y después satura el volante. El MPC no necesita la Control System Toolbox (`calcularLQR` resuelve Riccati sin `dlqr`).

## 3. Cómo meter este modelo en otro simulador

Todo sigue siendo MATLAB. Esta sección es para quien quiera usar este coche (MPC + perfil) en **sus propios simuladores** en lugar de los de esta carpeta, por ejemplo los que se monten para la competición.

### 3.1 Control lateral (MPC)

Se llama en **cada paso de la planta**, igual que el Pure Pursuit de la P4:

```matlab
[delta, mem_lat] = controlLateral(est, centro, p, mem_lat);
```

| Entrada | Qué es |
|---|---|
| `est` | Estructura con `X, Y, psi, vx, vy, r`. En E3 es el estado real; en E5, la salida de `estimadorEstado` (que da `vy = 0` y `r` del giróscopo). |
| `centro` | Línea central de la pista, matriz N×2 `[X Y]` (la de `generarPista`). Se supone conocida desde el principio. |
| `p` | Parámetros. El MPC usa los del vehículo (`m, Iz, ld, lt, Cad, Cat, mu_d, g`), `p.delta_max` y `p.dt`. Los ajustes del MPC (`p.mpc.*`) son opcionales: si no están, usa los valores por defecto de `controlLateralMPC`. |
| `mem_lat` | Memoria del controlador. Se inicializa **una vez** antes del bucle (`mem_lat = struct();` o `mem_lat.idx = 1;`) y se devuelve en cada llamada. Si se reinicia en cada paso, el MPC no funciona. |

Cosas a tener en cuenta:
- **`p.dt` tiene que ser el paso real de la planta.** El MPC cuenta las llamadas y recalcula cada `Ts/dt` pasos (25 con `dt = 2 ms`); entre medias mantiene el volante.
- La primera llamada prepara la pista (curvatura y rumbo) y tarda más que las siguientes.
- El volante sale ya saturado a `±p.delta_max`.

### 3.2 Perfil de velocidad

El perfil **va en el simulador, no en el controlador**. Para usarlo en un simulador de las prácticas hay que añadir dos líneas:

```matlab
perfil = perfilVelocidad(centro, p);                    % UNA vez, antes del bucle
...
v_ref = velocidadPerfil(perfil, X, Y, vx, p.perfil.t_ant);  % en cada paso, en lugar de p.v_set
```

En E5, `X, Y, vx` son los **estimados** (`est.X, est.Y, est.vx`). Si no se añade, el coche funciona igual con el MPC, pero a `p.v_set` constante.

### 3.3 Qué cambia respecto a las funciones de las prácticas

| Función | Cambio | Consecuencia al integrar |
|---|---|---|
| `simularE3_perfil` | Es `simularE3` (P4) con un único cambio: la consigna sale de `velocidadPerfil` en lugar de `p.v_set` (ver 3.2). Además guarda `v_ref`, `Fx`, `delta` y `a_y`. | Con el `simularE3` original funciona, pero sin perfil. |
| `simularE5_perfil` | Es el `simularE4` de la P5 con el selector `controlLateral` y la consigna del perfil. Se renombra porque en el proyecto `simularE4` es el ACC de la P3. | Con el simulador original de la P5 funciona si llama a `controlLateral` en lugar de al Pure Pursuit. |
| `controlVelocidadSimple` | Se llamaba `controlLongitudinal` en la P1, P2 y P4. Firma nueva `(v_ref, vx, e_int, dt, ctrl, p)` con anti-windup y límites `Fx_drive_max` / `Fx_brake_max`. | Un simulador que la llame con 5 argumentos da error: hay que pasar `ctrl` con `Kp` y `Ki`. |
| `controlLateral` | En `matlab/` es un selector (1 PP, 2 Stanley, 3 LQR, 4 MPC con `p.elegir_modelo`). En esta carpeta solo llama al MPC. | No hace falta `p.elegir_modelo`. |
| `errorLateral` | Devuelve además el rumbo del tramo (`tang`). | Compatible: quien pida una sola salida no nota el cambio. |
| `pasoDinamico`, `pasoCinematico`, `generarPista`, `sensores`, `estimadorEstado`, `frenadoEmergencia`, `controlLongitudinal` (ACC), `liderVel`, `informarVueltas`, `simularE1`, `simularE2`, `simularE4` | Sin cambios de lógica respecto a las prácticas. | — |

### 3.4 Hipótesis que asume el modelo

- La línea central de la pista se conoce antes de salir (el perfil y la previsión de curvatura la necesitan).
- El EKF no estima `vy`: el MPC trabaja con `vy = 0` en E5.
- El modelo interno del MPC es lineal (sin saturación de neumático). Funciona mientras el coche no pase del límite de agarre.

## 4. Qué hay en la carpeta (29 funciones + live script)

```
competicion/
├── competicion_scv.mlx      live script: parámetros + E1–E5
│
├── PLANTA
│   ├── pasoDinamico.m        bicicleta dinámica (P2)
│   └── pasoCinematico.m      solo para la comparación cinemático/dinámico de E2
│
├── PRUEBAS Y ESCENARIOS
│   ├── simularE1.m           aceleración y frenada
│   ├── simularE2.m           skidpad
│   ├── simularE3_perfil.m    autocross con perfil de velocidad
│   ├── simularE4.m           ACC
│   ├── simularE5_perfil.m    EKF + AEB con perfil de velocidad
│   ├── generarPista.m        pista de autocross (E3, E5)
│   ├── liderVel.m            coche líder (E4)
│   ├── errorLateral.m        error de seguimiento (E3, E5)
│   └── informarVueltas.m     tiempos de vuelta (E2)
│
├── CONTROL LONGITUDINAL
│   ├── controlVelocidadSimple.m   PI con anti-windup
│   └── controlLongitudinal.m      ACC (P3)
│
├── PERFIL DE VELOCIDAD
│   ├── perfilVelocidad.m     límite de curva + pasadas de frenada y aceleración
│   └── velocidadPerfil.m     consigna en la posición del coche (con anticipación t_ant)
│
├── CONTROL LATERAL (MPC)
│   ├── controlLateral.m      llama al MPC
│   ├── controlLateralMPC.m   ciclo del MPC
│   ├── prepararPista.m       rumbo y curvatura de la pista
│   ├── previewCurvatura.m    curvatura futura en el horizonte
│   ├── erroresSeguimiento.m  estado de errores [e_y, de_y, e_psi, de_psi]
│   ├── modeloErrores.m       modelo de errores discretizado
│   ├── calcularLQR.m         coste terminal (Riccati)
│   ├── matricesPrediccion.m  predicción condensada
│   ├── equilibrioCurva.m     estado y volante de equilibrio en curva
│   ├── construirQP_MPC.m     coste y restricciones del QP
│   └── resolverQP.m          quadprog, o sin restricciones si no está
│
└── ESTIMACIÓN Y SEGURIDAD (E5)
    ├── sensores.m            GPS (20 Hz) + IMU con ruido
    ├── estimadorEstado.m     EKF
    └── frenadoEmergencia.m   AEB por TTC
```

Todos los `.m` son copias idénticas de los de `matlab/`, salvo `controlLateral.m`, que aquí solo llama al MPC. Si se cambia uno allí, hay que volver a copiarlo aquí.
