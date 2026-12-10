# Competición · Proyecto SCV

Versión de entrega para la competición. La carpeta contiene **solo** lo que hace falta para correr las pruebas E1–E5 con la configuración final del monoplaza. No hay animaciones, ensayos ni controladores alternativos. Todo eso está en [`../matlab/`](../matlab/).

## Configuración del monoplaza

| Bloque | Qué se usa |
|---|---|
| Planta | `pasoDinamico`, la bicicleta dinámica de la P2. Interfaz sin cambios: `z_next = pasoDinamico(z, u, p, dt)`, con `z = [X, Y, psi, vx, vy, r]` y `u = [Fx, delta]`. |
| Control lateral | **MPC** (`p.elegir_modelo = 4`): previsión de curvatura, horizonte de 1 s y restricciones de volante (`quadprog`). |
| Control longitudinal | PI con anti-windup en E1–E3 (`controlVelocidadSimple`) y ACC de la P3 en E4–E5 (`controlLongitudinal`). |
| Consigna de velocidad | **Perfil de velocidad** en E3 y E5. Se calcula una vez con la curvatura de la pista (`perfilVelocidad`) y se consulta en cada paso (`velocidadPerfil`). En E5 la consulta se hace con la posición **estimada** por el EKF. |
| Estimación y seguridad (E5) | Un EKF fusiona GPS e IMU (`sensores` + `estimadorEstado`). Un AEB por TTC (`frenadoEmergencia`) frena ante el obstáculo. |

Ajustes del perfil, definidos en el livescript:

| Prueba | `eta` | `v_max` [m/s] | `a_fren` [m/s²] | `t_ant` [s] | Motivo |
|---|---|---|---|---|---|
| E3 | 0,85 | 16 | 6 | 0,4 | Estado perfecto |
| E5 | 0,70 | 11 | 6 | 0,6 | Más margen por el ruido del GPS/IMU |

## Cómo se ejecuta

1. En MATLAB, cambia la carpeta actual a `competicion/`. No hace falta añadir `matlab/` al path, porque esta carpeta es autosuficiente.
2. Abre `competicion_scv.mlx` y ejecuta *Run All*, o prueba a prueba.

Requisitos: MATLAB + Optimization Toolbox (`quadprog`). Si no está instalado, `resolverQP` resuelve el MPC sin restricciones y después satura el volante. La parte de cálculo del MPC (`calcularLQR`) no usa la Control System Toolbox.

## Qué hay en la carpeta (29 funciones + livescript)

```
competicion/
├── competicion_scv.mlx      livescript: parámetros + E1–E5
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
│   ├── controlLateral.m      selector (solo está el caso 4)
│   ├── controlLateralMPC.m   ciclo del MPC
│   ├── prepararPista.m       rumbo y curvatura de la pista
│   ├── previewCurvatura.m    curvatura futura en el horizonte
│   ├── erroresSeguimiento.m  estado de errores [e_y, de_y, e_psi, de_psi]
│   ├── modeloErrores.m       modelo de errores discretizado
│   ├── calcularLQR.m         coste terminal (Riccati)
│   ├── matricesPrediccion.m  predicción condensada
│   ├── equilibrioCurva.m     estado y volante de equilibrio en curva
│   ├── construirQP_MPC.m     coste y restricciones del QP
│   └── resolverQP.m          quadprog / qp / sin restricciones
│
└── ESTIMACIÓN Y SEGURIDAD (E5)
    ├── sensores.m            GPS (20 Hz) + IMU con ruido
    ├── estimadorEstado.m     EKF
    └── frenadoEmergencia.m   AEB por TTC
```

Todos los `.m` son copias idénticas de los de `matlab/`. Si se cambia uno allí, hay que volver a copiarlo aquí.

## Diferencias con los simuladores de las prácticas (importante para la integración)

- **El perfil de velocidad está en el simulador, no en el controlador.** `simularE3_perfil` y `simularE5_perfil` son copias de `simularE3` y `simularE5` con un único cambio: la consigna de velocidad sale de `velocidadPerfil` en lugar de `p.v_set`. Si se conectan los simuladores originales de las prácticas, el coche funciona igual, pero corre a `p.v_set` constante y sin perfil.
- **`controlVelocidadSimple`** cambia de firma: `(v_ref, vx, e_int, dt, ctrl, p)` frente a `(v_ref, vx, e_int, dt, p)` en la P4, porque añade anti-windup. Un `simularE3` original que la llame con 5 argumentos da error.
- **E5**: en la P5 el simulador se llama `simularE4`. Aquí es `simularE5_perfil`, porque `simularE4` ya es el ACC de la P3.
- **`controlLateral`** mantiene los casos 1–3 (Pure Pursuit, Stanley, LQR), pero sus funciones no están en esta carpeta. Con `p.elegir_modelo` distinto de 4 da "función no definida".
- El livescript es una copia de `matlab/proyecto_scv.mlx`. Debe quedarse con `p.usar_perfil = true` y sin la ampliación de E5 a tres vueltas, porque `simularE3`, `simularE5` y `simularE5_vueltas` no están en esta carpeta.
