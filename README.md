# Proyecto de SCV
## Simulación, mejora y modelado de un monoplaza en la competición de Formula Student Driverless
### Contexto de la asignatura

La asignatura Sistemas de Control de Vehículos aborda el modelado y control del comportamiento dinámico de un vehículo, con el objetivo de conseguir que responda de forma segura, estable y eficiente ante distintas condiciones de operación. El enfoque de la asignatura consiste en aplicar los fundamentos del control automático a problemas reales del ámbito de la automoción.

A lo largo del curso se estudian la dinámica y el modelado del vehículo, el control del tren de potencia y del chasis, y sistemas como el ABS, ESP o control de tracción. También se introducen tecnologías más avanzadas relacionadas con los sistemas ADAS y la conducción autónoma, trabajando con sensores, estimación y algoritmos de control.

En conjunto, la asignatura combina conocimientos de automoción, control automático, modelado y programación, buscando entender el vehículo como un sistema dinámico completo y aplicar técnicas de control a situaciones cercanas a las que aparecen en vehículos reales y autónomos.

### Qué se ha hecho en este proyecto

Partiendo de la planta `pasoDinamico` (modelo de bicicleta proporcionado en la Práctica 2 de la asignatura), el proyecto se centra en el análisis y la experimentación de los diferentes **controladores laterales** disponibles para el monoplaza de la competición FS Driverless:

1. **Pure Pursuit y Stanley**: dos controladores geométricos como punto de partida (PP dado en la P4).
2. **LQR por niveles (N0–N4)**: de una K fija a un LQR con prealimentación por curvatura y *gain scheduling* K(v).
3. **MPC por niveles**: previsión de curvatura, predicción, QP y restricciones de volante.
4. **Perfil de velocidad**: la consigna del control longitudinal sale de la curvatura de la pista en lugar de ser constante.
5. **E5 a tres vueltas**: vuelta de reconocimiento, mapa con la posición estimada por el EKF y perfil que se ajusta vuelta a vuelta.

---

## Estructura del repositorio

```
p_scv/
├── matlab/              código (planta, controladores, simuladores, ensayos) + proyecto_scv.mlx
│   ├── animacion/       piezas comunes de las animaciones
│   ├── figuras_*/       figuras y tablas que generan los ensayos 
│   └── videos/          vídeos de las pruebas (no se suben a git)
├── competicion/         versión optimizada para competición. (ver competicion/README.md)
└── docs/                memoria (01–05), anexos, figuras y referencias; índice en docs/README.md
```

## Mapa rápido de `matlab/`

> Punto de entrada: **`proyecto_scv.mlx`** (parámetros del vehículo con una sección por prueba: E1–E5 y la ampliación de E5 a tres vueltas).

```
En cada paso dt, el simulador (simularEx) hace:

  ┌─▶ 1. estado z = [X, Y, psi, vx, vy, r]
  │   2. controlLateral   → delta   (método según p.elegir_modelo)
  │   3. control de vel.  → Fx
  │   4. pasoDinamico(z, [Fx; delta]) → nuevo z
  └────────────────────────────┘
```

```
BASE
├─ Planta ............ pasoDinamico · pasoCinematico · (pasoLongitudinal_No_se_usa)
├─ Control long. ..... controlVelocidadSimple · controlLongitudinal (ACC) · liderVel
├─ Pruebas ........... E1 simularE1 · E2 simularE2 · E3 simularE3 · E4 simularE4 · E5 simularE5
├─ Animaciones ....... animarE1 … animarE5  (+ piezas en animacion/ · generarVideosPresentacion)
└─ Auxiliares ........ generarPista · errorLateral · informarVueltas · sensores · estimadorEstado · frenadoEmergencia

CONTROL LATERAL  ── controlLateral.m (selector)
├─ 1 Pure Pursuit .... controlLateralPP · buscarPuntoAdelante
│                      (ensayo: graficasPurePursuitVariasVel)
├─ 2 Stanley ......... controlLateralStanley · errorLateral
│                      (ensayo: graficasStanleyVariasVel)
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

PERFIL DE VELOCIDAD
├─ Cálculo ........... perfilVelocidad (una vez, antes de correr) · velocidadPerfil (en cada paso)
├─ Pruebas ........... simularE3_perfil · simularE5_perfil
├─ E5 a tres vueltas . simularE5_vueltas · mapaVuelta (mapa de la vuelta 1) · adaptarPerfil (ajuste por vuelta)
└─ Ensayo ............ demoPerfilVelocidad
```

| `p.elegir_modelo` | 1 | 2 | 3 | 4 |
|---|---|---|---|---|
| Método | Pure Pursuit | Stanley | LQR (nivel 0–4) | MPC |

**Ejecutar:** las pruebas oficiales desde `proyecto_scv.mlx`. Los ensayos (`ensayoNivelesLQR`, `comparativaE3`, `sensibilidadQR`, `pruebaMPC_E3`, `demoPerfilVelocidad`…) se lanzan por nombre desde la ventana de comandos con `matlab/` como carpeta actual; cargan sus parámetros solos. Los vídeos de la presentación se generan con `generarVideosPresentacion` (salen en `matlab/videos/`).

**Dónde se guardan los resultados:**

| Carpeta | Qué contiene | Script que la genera |
|---|---|---|
| `matlab/figuras_comparativa/` | PP vs Stanley vs LQR en E3 (trayectoria, error, volante, métricas vs v) | `comparativaE3` |
| `matlab/figuras_QR/` | Sensibilidad del LQR a los pesos Q y R | `sensibilidadQR` |
| `matlab/figuras_robustez/` | LQR con planta distinta a la nominal | `robustezLQR` |
| `matlab/figuras_sensores/` | Controladores con estado estimado por el EKF | `sensoresLQR` |
| `docs/figuras/` | Figuras de la memoria (niveles del LQR y del MPC, PP, Stanley, perfil) | `ensayoNivelesLQR`, `graficas*VariasVel`, `demoPerfilVelocidad`… (detalle en `docs/anexos/A_mapa_codigo.md`) |

**Requisitos:** MATLAB + Control System Toolbox (`dlqr`, niveles 0–2 del LQR). Optimization Toolbox (`quadprog`) para el MPC con restricciones. Las animaciones solo usan MATLAB base.

---

## Compatibilidad con el código aportado por el profesor 

La planta conserva la interfaz original `z_next = pasoDinamico(z, u, p, dt)`, con `z = [X, Y, psi, vx, vy, r]` y `u = [Fx, delta]`. Diferencias deliberadas respecto a las prácticas:

| Archivo | Original (prácticas) | En este repo | Motivo |
|---|---|---|---|
| `controlVelocidadSimple.m` | `(v_ref, vx, e_int, dt, p)`, ganancia en `p.Kp_v` | `(v_ref, vx, e_int, dt, ctrl, p)`, ganancias en `ctrl.Kp`, `ctrl.Ki` | PI con anti-windup (no integra con el actuador saturado). Un `simularE*` original que llame con 5 argumentos dará error: usar los `simularE*` de este repo. |
| `simularE3_perfil.m`, `simularE5_perfil.m`, `simularE5_vueltas.m` | — (no existen) | Copias de `simularE3` / `simularE5` con la consigna de velocidad sacada del perfil | No se modifican los simuladores originales: los nuevos son archivos aparte con la misma planta y los mismos controladores. |
| `animarE1.m` … `animarE5.m` | — (no existen en las prácticas) | Propias, hechas desde cero; usan las piezas de `animacion/` | Solo sirven para visualizar: no intervienen en la simulación. `av2_legado.m` acepta las llamadas de la primera versión. |
| `simularE5.m` | `simularE4(z0, p, centro, obst, dt)` en la P5 | `simularE5` (misma lógica, con el selector `controlLateral` y más registro) | En el proyecto `simularE4` ya es el ACC de la P3. |

## Competición

La carpeta [`competicion/`](competicion/) es la versión de entrega. Contiene solo lo necesario para correr E1–E5 con la configuración final (29 funciones + `competicion_scv.mlx`), sin animaciones, ensayos ni controladores alternativos. Detalle en **[competicion/README.md](competicion/README.md)**.

- **Configuración:** planta `pasoDinamico` + control lateral **MPC** + **perfil de velocidad** en E3 y E5 (`simularE3_perfil`, `simularE5_perfil`). En E1, E2 y E4 no interviene el control lateral.
- **Ejecutar:** carpeta actual `competicion/`, abrir `competicion_scv.mlx` y *Run All*. No hace falta `matlab/` en el path.
- **Para usar este coche en los simuladores de origen**: cómo llamar al MPC, qué parámetros necesita, cómo añadir el perfil y qué cambia respecto a las funciones de las prácticas, en [competicion/README.md §3](competicion/README.md#3-cómo-meter-este-modelo-en-otro-simulador). Si el simulador no incluye el perfil, el coche corre a `p.v_set` constante.
- Los `.m` son copias idénticas de los de `matlab/` (salvo `controlLateral.m`, que solo llama al MPC). Si se cambia uno allí, hay que volver a copiarlo.

## Licencia

- **Código** (`matlab/`, `competicion/`): [MIT](LICENSE).
- **Documentación y figuras** (`docs/`, figuras y tablas generadas): [CC BY 4.0](LICENSE-docs).
- **Excepción:** los archivos de código base proporcionados por el profesorado de la asignatura en las prácticas P1–P5 (p. ej. `pasoDinamico.m`, `pasoCinematico.m`, `simularE1–E5.m`, `generarPista.m`) se incluyen, con sus modificaciones, para poder ejecutar y evaluar el proyecto; sus partes originales pertenecen a sus autores y no quedan cubiertas por la licencia MIT.

Si usas este trabajo, cítalo con los datos de [`CITATION.cff`](CITATION.cff).
