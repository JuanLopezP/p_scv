# Proyecto de SCV
## Simulación, mejora y modelado de un monoplaza en la competición de Formula Student Driverless
### Contexto de la asignatura

La asignatura Sistemas de Control de Vehículos aborda el modelado y control del comportamiento dinámico de un vehículo, con el objetivo de conseguir que responda de forma segura, estable y eficiente ante distintas condiciones de operación. El enfoque de la asignatura consiste en aplicar los fundamentos del control automático a problemas reales del ámbito de la automoción.

A lo largo del curso se estudian la dinámica y el modelado del vehículo, el control del tren de potencia y del chasis, y sistemas como el ABS, ESP o control de tracción. También se introducen tecnologías más avanzadas relacionadas con los sistemas ADAS y la conducción autónoma, trabajando con sensores, estimación y algoritmos de control.

En conjunto, la asignatura combina conocimientos de automoción, control automático, modelado y programación, buscando entender el vehículo como un sistema dinámico completo y aplicar técnicas de control a situaciones cercanas a las que aparecen en vehículos reales y autónomos.

---

## Estructura del repositorio

```
p_scv/
├── matlab/              código (planta, controladores, simuladores, ensayos) + proyecto_scv.mlx
└── docs/                memoria por secciones, apuntes y contexto de implementación
```

## Mapa rápido de `matlab/`

> Punto de entrada: **`proyecto_scv.mlx`** (una sección por prueba, E1–E5).
> Explicación completa de cada archivo y de cada nivel: **[docs/contexto_implementacion.md](docs/contexto_implementacion.md)**.

```
simularEx ──▶ controlLateral (p.elegir_modelo) ──▶ u = [Fx; delta] ──▶ pasoDinamico
    ▲                                                                       │
    └──────────────────── z = [X, Y, psi, vx, vy, r] ◀──────────────────────┘
```

```
BASE
├─ Planta ............ pasoDinamico · pasoCinematico · (pasoLongitudinal_No_se_usa)
├─ Control long. ..... controlVelocidadSimple · controlLongitudinal (ACC) · liderVel
├─ Pruebas ........... E1 simularE1 · E2 simularE2 · E3 simularE3 · E4 simularE4 · E5 simularE5
├─ Animaciones ....... animarE1 … animarE5
└─ Auxiliares ........ generarPista · errorLateral · informarVueltas · sensores · estimadorEstado · frenadoEmergencia

CONTROL LATERAL  ── controlLateral.m (selector)
├─ 1 Pure Pursuit .... controlLateralPP · buscarPuntoAdelante
├─ 2 Stanley ......... controlLateralStanley · errorLateral
├─ 3 LQR ............. controlLateralLQR_niveles  (p.lqr.nivel)
│   ├─ N0 K fija (dlqr), errores sin interpolar ....... controlLateralLQR_N0 · modeloEuler · gananciaLQR_Euler
│   ├─ N1 + errores sobre pista interpolada ........... controlLateralLQR_N1 · prepararPista · erroresSeguimiento
│   ├─ N2 + prealimentación por curvatura ............. controlLateralLQR_N2
│   ├─ N3 + Riccati a mano ............................ controlLateralLQR_N3 · calcularLQR · riccatiNivel3
│   ├─ N4 + gain scheduling K(v) y ZOH  (LQR final) ... controlLateralLQR_N4 → controlLateralLQR · modeloErrores · tablaGananciasLQR · gananciasNivel4
│   ├─ Ensayos ........ parametrosLQR · ensayoNivelesLQR · comparativaE3
│   └─ Cierre ......... sensibilidadQR · robustezLQR · sensoresLQR(_pesos) · pruebaE5_LQR
│                       (simularE3_conDelta · simularE3_robusto · simularE3_estimado)
└─ 4 MPC ............. controlLateralMPC · resolverQP · parametrosMPC
    ├─ N1 Previsión de curvatura ...... previewCurvatura · verPistaYCurvatura · pruebaNivel1_preview
    ├─ N2 Predicción condensada ....... matricesPrediccion · pruebaNivel2_prediccion
    ├─ N3 Coste y QP sin restricciones  equilibrioCurva · construirQP_MPC · pruebaNivel3_MPCvsLQR
    ├─ N4 Restricciones de volante .... construirQP_MPC + resolverQP (quadprog) · pruebaNivel4_restricciones
    └─ N5 MPC completo en E3 .......... controlLateralMPC (+ variante agarre) · pruebaMPC_E3
                                        (simularE3_conTelemetria)
```

| `p.elegir_modelo` | 1 | 2 | 3 | 4 |
|---|---|---|---|---|
| Método | Pure Pursuit | Stanley | LQR (nivel 0–4) | MPC |

**Ejecutar:** las pruebas oficiales desde `proyecto_scv.mlx`. Los ensayos (`ensayoNivelesLQR`, `comparativaE3`, `sensibilidadQR`, `pruebaMPC_E3`…) se lanzan por nombre desde la ventana de comandos con `matlab/` como carpeta actual; cargan sus parámetros solos.

**Requisitos:** MATLAB + Control System Toolbox (`dlqr`, niveles 0–2 del LQR). Optimization Toolbox (`quadprog`) para el MPC con restricciones.

---

## Compatibilidad con el código del profesor

La planta conserva la interfaz original `z_next = pasoDinamico(z, u, p, dt)`, con `z = [X, Y, psi, vx, vy, r]` y `u = [Fx, delta]`. Diferencias deliberadas respecto a las prácticas:

| Archivo | Original (prácticas) | En este repo | Motivo |
|---|---|---|---|
| `controlVelocidadSimple.m` | `(v_ref, vx, e_int, dt, p)`, ganancia en `p.Kp_v` | `(v_ref, vx, e_int, dt, ctrl, p)`, ganancias en `ctrl.Kp`, `ctrl.Ki` | PI con anti-windup (no integra con el actuador saturado). Un `simularE*` original que llame con 5 argumentos dará error: usar los `simularE*` de este repo. |

<!-- TODO Juan: añadir aquí cualquier otro cambio de firma o de nombre (p. ej. simularE5 vs simularE4 de la P5). -->

## Licencia

- **Código** (`matlab/`, `competicion/`): [MIT](LICENSE).
- **Documentación y figuras** (`docs/`, figuras y tablas generadas): [CC BY 4.0](LICENSE-docs).
- **Excepción:** los archivos de código base proporcionados por el profesorado de la asignatura en las prácticas P1–P5 (p. ej. `pasoDinamico.m`, `pasoCinematico.m`, `simularE1–E5.m`, `animarE1–E5.m`, `generarPista.m`) se incluyen, con sus modificaciones, para poder ejecutar y evaluar el proyecto; sus partes originales pertenecen a sus autores y no quedan cubiertas por la licencia MIT. 

Si usas este trabajo, cítalo con los datos de [`CITATION.cff`](CITATION.cff).
