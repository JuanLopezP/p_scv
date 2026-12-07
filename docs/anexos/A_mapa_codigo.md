# Contexto de implementación: mapa detallado de `matlab/`

Documento de referencia con la explicación de cada archivo MATLAB del proyecto, por bloques. Para una vista rápida, ver el [README](../../README.md).

## Cómo está organizado

Todos los `.m` están en la misma carpeta (MATLAB los encuentra sin `addpath`). Para orientarse, piensa en el bucle que comparten todas las pruebas:

```
simularEx (escenario) ──referencia──▶ controladores ──u = [Fx; delta]──▶ planta (pasoDinamico)
        ▲                                                                       │
        └────────────────── estado z = [X; Y; psi; vx; vy; r] ◀─────────────────┘
```

El **control lateral** entra siempre por el selector `controlLateral(est, path, p, mem)`, que elige el método con `p.elegir_modelo`:

| `p.elegir_modelo` | Método | Archivo que llama |
|---|---|---|
| 1 | Pure Pursuit | `controlLateralPP` |
| 2 | Stanley | `controlLateralStanley` |
| 3 | LQR (nivel con `p.lqr.nivel`, 0–4; por defecto 4) | `controlLateralLQR_niveles` |
| 4 | MPC | `controlLateralMPC` |

### Punto de entrada

| Archivo | Qué es |
|---|---|
| `proyecto_scv.mlx` | Livescript principal. Define los parámetros del vehículo y tiene una sección por prueba (E1–E5): parámetros de la prueba, simulación, resultados y la llamada (comentada) a la animación. Es lo que se ejecuta para ver las pruebas oficiales. |

---

## 1. Base: planta, simuladores de las pruebas y animaciones

### 1.1 Plantas (la "realidad" del simulador)

| Archivo | Qué hace |
|---|---|
| `pasoDinamico.m` | **Planta del profesor (P2)**. Bicicleta dinámica: `z_next = pasoDinamico(z, u, p, dt)`, con `z = [X, Y, psi, vx, vy, r]` y `u = [Fx, delta]`. Neumático lineal saturado a `mu·Fz`, resistencias de la P1, Euler explícito. **No se modifica.** |
| `pasoCinematico.m` | Bicicleta cinemática (P2), misma interfaz. Solo la usa E2 para comparar con la dinámica. |
| `pasoLongitudinal_No_se_usa.m` | Planta longitudinal de la P1 (`z = [x; vx]`). No la usa ningún simulador; se guarda como referencia. |

### 1.2 Control longitudinal

| Archivo | Qué hace | Lo usa |
|---|---|---|
| `controlVelocidadSimple.m` | PI de velocidad con saturación de `Fx` y anti-windup | E1, E2, E3 |
| `controlLongitudinal.m` | ACC: modo velocidad y modo distancia al líder, limitación de jerk | E4, E5 |
| `liderVel.m` | Perfil de velocidad del coche líder (acelera, crucero, frena) | E4 |

### 1.3 Simuladores de las pruebas (escenarios)

| Prueba | Simulador | Animación | Qué fija |
|---|---|---|---|
| E1 Aceleración y frenada | `simularE1.m` | `animarE1.m` | Recta, `delta = 0`, PI de velocidad |
| E2 Skidpad | `simularE2.m` (+ `informarVueltas.m`) | `animarE2.m` | Velocidad constante y `delta` fijo de Ackermann. Se ejecuta con `@pasoDinamico` y `@pasoCinematico` |
| E3 Autocross | `simularE3.m` (+ `generarPista.m`) | `animarE3.m` | Pista cerrada de conos; el volante lo decide `controlLateral` |
| E4 ACC | `simularE4.m` | `animarE4.m` | Seguir a un líder guionizado (`liderVel`), `delta = 0` |
| E5 EKF + frenado de emergencia (P5) | `simularE5.m` | `animarE5.m` | Autocross con estado **estimado** y obstáculo |

Funciones auxiliares de la base:

| Archivo | Qué hace |
|---|---|
| `generarPista.m` | Genera la línea central y los conos izquierdo y derecho del autocross |
| `informarVueltas.m` | Imprime el tiempo de la 2ª vuelta del skidpad y si se sale del carril |
| `errorLateral.m` | Error lateral con signo (>0 a la izquierda) respecto al punto más cercano del camino, y rumbo de ese segmento |
| `sensores.m` | Sensores de la P5 (profesor): GPS ruidoso e intermitente + IMU |
| `estimadorEstado.m` | EKF GPS + IMU de la P5. Estima `[X, Y, psi, vx]`; **no estima `vy`** (devuelve 0) |
| `frenadoEmergencia.m` | AEB por tiempo hasta colisión (TTC) de la P5, con cerrojo |

**Cómo ejecutar:** abrir `proyecto_scv.mlx` y ejecutar la sección de la prueba. Para ver la animación, descomentar la línea `animarEx(...)` del final de cada sección.

---

## 2. Pure Pursuit (`p.elegir_modelo = 1`)

| Archivo | Qué hace |
|---|---|
| `controlLateralPP.m` | Ley geométrica: `delta = atan(2·L·sin(alpha)/Ld)`, con distancia de anticipación `Ld = Ld0 + kLd·vx` |
| `buscarPuntoAdelante.m` | Busca en el camino el punto objetivo a distancia `Ld`, re-anclando el índice al punto más cercano |

**Cómo ejecutar:** sección E3 de `proyecto_scv.mlx` con `p.elegir_modelo = 1`.

---

## 3. Stanley (`p.elegir_modelo = 2`)

| Archivo | Qué hace |
|---|---|
| `controlLateralStanley.m` | `delta = −e_psi − atan(k_st·e_y / (ks_st + vx))`, con `e_y` medido en el eje delantero (`X + ld·cos psi`) |
| `errorLateral.m` | Da el error lateral y el rumbo del segmento (segunda salida `tang`, añadida para Stanley) |

**Cómo ejecutar:** sección E3 de `proyecto_scv.mlx` con `p.elegir_modelo = 2`.

---

## 4. LQR por niveles (`p.elegir_modelo = 3`, nivel con `p.lqr.nivel`)

Cada nivel añade **una** mejora al anterior y corrige un fallo concreto. El sub-selector es `controlLateralLQR_niveles.m`.

### 4.1 Archivos comunes del LQR

| Archivo | Qué hace | Niveles |
|---|---|---|
| `controlLateralLQR_niveles.m` | Sub-selector: llama a `controlLateralLQR_N<k>` según `p.lqr.nivel` (por defecto 4) | todos |
| `modeloEuler.m` | Modelo de bicicleta lineal en errores a `vx = v_set`, discretizado con Euler, y pesos Q, R de Bryson | 0–3 |
| `gananciaLQR_Euler.m` | K con `dlqr` sobre `modeloEuler` (necesita Control System Toolbox) | 0–2 |
| `prepararPista.m` | Precalcula una vez el rumbo de referencia `psi_ref` y la curvatura `kappa` de cada punto de la pista | 1–4 (y MPC) |
| `erroresSeguimiento.m` | Estado del LQR `x = [e_y; de_y; e_psi; de_psi]` sobre la pista interpolada, con `de_psi = r − vx·kappa` | 1–4 (y MPC) |
| `calcularLQR.m` | Resuelve la ecuación de Riccati discreta por iteración, sin toolbox | 3–4 (y MPC) |
| `modeloErrores.m` | Modelo en errores a cualquier `vx`, continuo y discretizado exacto (ZOH), con término de curvatura `E` | 4 (y MPC) |
| `tablaGananciasLQR.m` | Tabla K(v) y prealimentación para v = 2..16 m/s (gain scheduling) | 4 |
| `parametrosLQR.m` | Los mismos parámetros que `proyecto_scv.mlx` (vehículo + E3) para ejecutar los ensayos sin el livescript | ensayos |

### 4.2 Niveles

| Nivel | Archivo | Qué añade | Qué arregla / qué fallo deja | Usa |
|---|---|---|---|---|
| **N0** | `controlLateralLQR_N0.m` | LQR mínimo: K fija con `dlqr`, errores con `errorLateral`, `de_psi = r` (supone recta), sin prealimentación | Deja: volante en "peine" por los saltos de `psi_ref` entre segmentos, y desvío en curva | `gananciaLQR_Euler`, `modeloEuler`, `errorLateral` |
| **N1** | `controlLateralLQR_N1.m` | Errores medidos sobre la pista interpolada | Arregla el peine. Deja el desvío en curva | + `prepararPista`, `erroresSeguimiento` |
| **N2** | `controlLateralLQR_N2.m` | Prealimentación por curvatura `delta_ff = L·kappa + Kv·vx²·kappa + k3·e_psi_ss` (Rajamani, cap. 3) | Arregla el desvío en curva | igual que N1 |
| **N3** | `controlLateralLQR_N3.m` | K calculada resolviendo Riccati a mano en lugar de `dlqr` | No cambia ningún resultado: comprueba de dónde sale K y quita la dependencia de la toolbox | + `calcularLQR` |
| **N4** | `controlLateralLQR_N4.m` → `controlLateralLQR.m` | Gain scheduling K(vx) y discretización exacta (ZOH). **Es el LQR final.** `N4` solo llama a `controlLateralLQR` | En E3 casi no cambia nada (vx casi constante) | + `modeloErrores`, `tablaGananciasLQR` |

### 4.3 Scripts de estudio por nivel

| Script | Qué hace | Salida |
|---|---|---|
| `ensayoNivelesLQR.m` | Simula en E3 los niveles 0–4 (y PP, Stanley) a 7–10 m/s | `figuras_niveles/` (N\<k\>_7ms, zoom del peine, comparativa de e_y) |
| `riccatiNivel3.m` | Nivel 3: evolución de K en cada iteración de Riccati, comparación con `dlqr`, efecto de R ×100 | Figuras en pantalla |
| `gananciasNivel4.m` | Nivel 4: cuánto cambia K con la velocidad y comparación con la K fija de los niveles 0–3 | Figuras en pantalla |

### 4.4 Comparativa con PP y Stanley

| Script | Qué hace | Salida |
|---|---|---|
| `comparativaE3.m` | PP vs Stanley vs LQR final en E3 a 7–10 m/s | `figuras_comparativa/` (C1–C5 + `tabla_comparativa.md`) |

### 4.5 Cierre del LQR (sensibilidad, robustez, sensores)

| Paso | Script | Simulador que usa | Qué estudia | Salida |
|---|---|---|---|---|
| 1 | `sensibilidadQR.m` | `simularE3_conDelta` | Barridos de R y del peso de `e_y`, caso sin peso en `e_psi` | `figuras_QR/` |
| 2 | `robustezLQR.m` | `simularE3_robusto` | Controlador con parámetros nominales y planta con rigidez de deriva, masa o agarre alterados | `figuras_robustez/` |
| 3 | `sensoresLQR.m` | `simularE3_estimado` | LQR con GPS + IMU + EKF en lugar del estado perfecto; caso con `vy` real para medir lo que se pierde | `figuras_sensores/` |
| 3b | `sensoresLQR_pesos.m` | `simularE3_estimado` | LQR con EKF a 8 m/s y pesos más suaves (con el estado estimado la K de Bryson satura el volante) | Figuras en pantalla |
| E5 | `pruebaE5_LQR.m` | `simularE5` | E5 completo con PP, Stanley y LQR (R normal y R ×1000) | Figuras en pantalla |

Simuladores de ensayo (copias de `simularE3`; **el del profesor no se toca**):

| Archivo | Diferencia con `simularE3` |
|---|---|
| `simularE3_conDelta.m` | Registra además `delta` y `a_y` |
| `simularE3_robusto.m` | El controlador usa `p_ctrl` y la planta usa `p_planta` |
| `simularE3_estimado.m` | Los controladores reciben el estado estimado por el EKF (`sensores` + `estimadorEstado`) |

**Cómo ejecutar los ensayos del LQR:** con la carpeta `matlab/` como carpeta actual, escribir el nombre del script en la ventana de comandos (p. ej. `ensayoNivelesLQR`). Si no existe `p` en el workspace, cargan `parametrosLQR` solos. Las carpetas de figuras se crean dentro de `matlab/`.

---

## 5. MPC por niveles (`p.elegir_modelo = 4`)

El MPC reutiliza del LQR `modeloErrores`, `prepararPista`, `erroresSeguimiento` y `calcularLQR`. Sigue el ciclo del Tema 3.3 (diap. 13): **medir, predecir, optimizar, aplicar solo el primer movimiento y repetir**, cada `Ts` del MPC (no cada `dt` de la planta); entre medias mantiene `delta` (ZOH).

```
controlLateral (caso 4)
 └─ controlLateralMPC
     ├─ 1ª vez: prepararPista
     └─ cada Ts:
         1 Medir      erroresSeguimiento                      → x0
         2 Predecir   modeloErrores · calcularLQR (P terminal) · matricesPrediccion · equilibrioCurva · previewCurvatura
         3 Optimizar  construirQP_MPC → resolverQP             → U = [delta_0 … delta_N-1]
         4 Aplicar    solo delta_0
```

### 5.1 Archivos comunes del MPC

| Archivo | Qué hace |
|---|---|
| `controlLateralMPC.m` | **El MPC final.** Ciclo completo con la interfaz `(est, path, p, mem)`. Todos los parámetros en `p.mpc.*` son opcionales (valores por defecto en `opcionesMPC`, al final del archivo). Guarda en `mem` el tiempo de cálculo de cada llamada |
| `resolverQP.m` | Único archivo que depende de un toolbox: `quadprog` (MATLAB) → `qp` (Octave) → si no hay ninguno o el QP falla, solución sin restricciones `−H\f` y saturación |
| `parametrosMPC.m` | Los parámetros de `proyecto_scv.mlx` + bloque `p.mpc` (Ts = 0,05 s, N = 20, Q, R, S, Δδ_max, restricciones, agarre, solver) |
| `verPistaYCurvatura.m` | Ayuda para leer la figura del nivel 1: pista en planta y `kappa(s)` con las mismas marcas de distancia y los puntos del horizonte |

Opciones útiles de `p.mpc`: `restricciones` (true/false), `usar_agarre` (restricción blanda de `a_y`), `usar_preview` (false = MPC "ciego" a la curva que viene, para ensayos), `Ts`, `N`, `S`, `ddmax`.

### 5.2 Niveles

| Nivel | Archivo | Qué hace | Prueba |
|---|---|---|---|
| **N1** Previsión | `previewCurvatura.m` | Curvatura `kappa_0..kappa_N` en los puntos por los que pasará el coche en el horizonte (`s_i = s0 + i·vx·Ts`), con la pista cerrada | `pruebaNivel1_preview.m` |
| **N2** Predicción | `matricesPrediccion.m` | Predicción condensada `X = Phi·x0 + Gam·U + Lam·W` | `pruebaNivel2_prediccion.m` (frente al modelo paso a paso y frente a `pasoDinamico`) |
| **N3** Coste y QP sin restricciones | `equilibrioCurva.m` + `construirQP_MPC.m` | Estado y volante de equilibrio en curva (la "prealimentación" del MPC) y coste escrito como QP `0.5·U'HU + f'U` con coste terminal de Riccati | `pruebaNivel3_MPCvsLQR.m` (el MPC sin restricciones con κ constante debe dar el mismo δ₀ que el LQR + ff) |
| **N4** Restricciones de volante | `construirQP_MPC.m` (`Ain`, `bin`) + `resolverQP.m` | `|delta_i| ≤ delta_max` y `|delta_i − delta_{i−1}| ≤ Δδ_max·Ts` dentro del QP, resuelto con `quadprog` | `pruebaNivel4_restricciones.m` (coche desviado 1 m a 9 m/s: MPC + saturación a posteriori frente a restricciones dentro del QP, que replanifica todo el horizonte) |
| **N5** MPC completo en E3 | `controlLateralMPC.m` + caso 4 de `controlLateral.m` | El ciclo entero en lazo cerrado con la planta. Variante **MPC + agarre**: `|vx·r_i| ≤ mu·g + eps`, restricción blanda con holgura penalizada (`p.mpc.usar_agarre = true`) | `pruebaMPC_E3.m` con `simularE3_conTelemetria.m` |

### 5.3 Ensayo en E3

| Archivo | Qué hace |
|---|---|
| `pruebaMPC_E3.m` | PP, Stanley, LQR con ff, MPC sin restricciones y MPC con restricciones a 7–10 m/s. Tabla en consola: \|e\| medio y máximo, tiempo de vuelta, `a_y` máx., % de volante saturado, dδ/dt (2 ms y ventanas de 50 ms) y tiempo de cálculo del MPC por llamada |
| `simularE3_conTelemetria.m` | Copia de `simularE3` que registra `delta`, `a_y` y devuelve la memoria del controlador (tiempos de cálculo). El simulador del profesor no se toca |

**Cómo ejecutar:**
- Pruebas por nivel: `pruebaNivel1_preview`, `pruebaNivel2_prediccion`, `pruebaNivel3_MPCvsLQR`, `pruebaNivel4_restricciones` (cargan `parametrosMPC` solos).
- Ensayo completo: `pruebaMPC_E3`. Con agarre: `con_agarre = true; pruebaMPC_E3`. Una sola velocidad: `vs = 8; pruebaMPC_E3`.
- En el livescript: sección E3 con `p.elegir_modelo = 4`.

---

## 6. Otros archivos de `matlab/`

| Archivo | Qué es |
|---|---|
| `controlLateralLQRsimple.m` | Variante antigua del LQR (23-11-2026), anterior a los niveles. No la llama ningún selector |
| `figuras_QR/`, `figuras_comparativa/`, `figuras_robustez/`, `figuras_sensores/` | Figuras y tablas generadas por los scripts de §4. Se regeneran al ejecutarlos |
| `*.mp4` | Vídeos de la animación de E3 (ignorados por git) |

## Requisitos

- MATLAB. **Control System Toolbox** (`dlqr`) para los niveles 0–2 del LQR y para la comparación de `riccatiNivel3`. Los niveles 3–4 no la necesitan.
- **Optimization Toolbox** (`quadprog`) para el MPC con restricciones (niveles 4–5). Sin ella, `resolverQP` cae a `qp` (Octave) o a la solución sin restricciones + saturación.
