# 05a. Línea base: Pure Pursuit y Stanley

> Gran parte ya está en el apartado [Resultados detallados](#resultados-detallados) (antes `06_resultados.md`) §1–5. Aquí resumes y enlazas; no lo copies entero.

## 1. Montaje común de las pruebas
Ver tabla de [Resultados detallados](#resultados-detallados) §1 (planta, `simularE3`, pista, `dt`, métricas). Interfaz: `[delta, mem] = f(est, path, p, mem)` con selector `controlLateral.m`.

## 2. Pure Pursuit
- **Qué quería probar:** ✍️
- **Qué hice:** `controlLateralPP.m` (ley de la P4, punto de referencia en el CG).
- **Figura:** `figuras/PP_ey_8ms.png`
- **Pruebas y ajustes:** ✍️ barrido de v 5–11 m/s (codo a 8–9 m/s); efecto de `Ld0` y `kLd` si los tocaste.
- **Qué aprendí:** ✍️ Error ≈ 0,6 m en todas las v. Explica por qué: no ve la deriva ni la curvatura.

> ✍️ Incidencia (1–2 líneas): el resultado a 8 m/s salió por error de sección del livescript (E5 pisaba `p`). Fuente: `PROCEDIMIENTO_LQR.md` §10.

## 3. Stanley
- **Qué quería probar:** ✍️
- **Qué hice:** `controlLateralStanley.m` (Thrun et al. 2006, §9.2, ec. 7).
- **Figura:** `figuras/pp_vs_stanley.png`
- **Pruebas y ajustes:** ✍️ ajuste de k y k_s ([Resultados detallados](#resultados-detallados) §4); diagnóstico del pico a 10 m/s ([Resultados detallados](#resultados-detallados) §5.1).
- **Qué aprendí:** ✍️ Mejor a 7–8 m/s; pico de 1,05 m a 10 m/s.

> ⚠️ Corrige la conclusión de [Resultados detallados](#resultados-detallados) §3: los 33 rad/s de dδ/dt son vibración, no giro sostenido (1–2 rad/s en ventana de 50 ms). Fuente: `LEEME_MPC.md` §3.

## 4. Qué deja pendiente la línea geométrica
> ✍️ 3 líneas: sin modelo dinámico ni anticipación de la curva → motiva el LQR. Fuente: `comparativa_escalera.md` §2.

---

## Resultados detallados

> Texto íntegro del antiguo `06_resultados.md` (06 · Resultados: control lateral en Autocross (E3)). Los apartados de arriba lo resumen.

### 1. Montaje de las pruebas

| Elemento | Valor | Origen |
|---|---|---|
| Planta | `pasoDinamico` (bicicleta dinámica, neumático lineal con saturación), sin modificar | P2 / P4 del profesor |
| Simulador | `simularE3` sin modificar | P4 del profesor |
| Pista | `generarPista(3.0)`: carril de 3 m de ancho | P4 del profesor |
| Paso de integración | `p.dt = 0.002` s | Live Script |
| Control longitudinal | PI de velocidad (`p.Kp_v = 800`, `p.Ki_v = 200`), consigna constante `p.v_set` | P4 |
| Estado inicial | Primer punto de la pista, orientado hacia el segundo, `vx = 0,5·v_set` | P4 |
| Saturación de dirección | `p.delta_max = 0.5` rad (≈ 29°) | Elección propia |
| Neumático | `p.mu_t = 1.5`, `Cad = 35000`, `Cat = 50000` N/rad | P2 |

**Métrica.** `hist.ect` es el error lateral del **CG** respecto a la línea central (`errorLateral(z(1), z(2), centro)`, > 0 a la izquierda). Se dan su media en valor absoluto, su máximo en valor absoluto y el tiempo de vuelta.

**Organización del código.** La ley de cada controlador está en su propio archivo con la misma firma `[delta, mem] = f(est, path, p, mem)`:

- `controlLateralPP.m`: Pure Pursuit de la P4 (sin cambios en la ley).
- `controlLateralStanley.m`: Stanley (sección 3).
- `controlLateral.m`: selector. `simularE3` sigue llamando a `controlLateral`, así que la interfaz del profesor no cambia.

### 2. Línea base: Pure Pursuit

Ley (Coulter, 1992; P4): δ = atan(2L·sin α / L_d), con L_d = `p.Ld0 + p.kLd·vx` (`Ld0 = 2` m, `kLd = 0,3` s). Particularidad de la P4: el punto de referencia es el **CG** (`est.X`, `est.Y`), no el eje trasero del PP clásico.

### 3. Implementación de Stanley

#### 3.1 Ley de control

Fuente: Thrun et al. (2006), §9.2, ec. 7. El término de suavizado k_s se añade en Hoffmann et al. (2007); no está en la ec. 7.

Con nuestra convención (e_y > 0 a la izquierda del path; e_ψ = ψ − ψ_ref; δ > 0 gira a la izquierda en `pasoDinamico`):

$$
\delta = -\,e_\psi \;-\; \arctan\!\left(\frac{k\, e_{y,f}}{k_s + v_x}\right), \qquad |\delta| \le \delta_{max}
$$

| Paso | Cálculo en `controlLateralStanley.m` |
|---|---|
| Punto de referencia | Eje delantero: X_f = X + l_d·cos ψ, Y_f = Y + l_d·sin ψ |
| Error lateral y rumbo del path | `[e_y, psi_ref] = errorLateral(Xf, Yf, path)` (punto más cercano y tangente del segmento) |
| Error de rumbo | e_ψ = ψ − ψ_ref, envuelto a [−π, π] con `atan2(sin, cos)` |
| Término de rumbo | `d_rumbo = -e_psi` (morro girado a la izquierda → girar a la derecha) |
| Término lateral | `d_lat = -atan(k·e_y/(k_s + vx))` (coche a la izquierda → girar a la derecha) |
| Saturación | ±`p.delta_max` |

**Signos frente a otras fuentes.** En Thrun (2006) y en Ding (Medium), los dos términos aparecen con signo + porque allí ψ(t) se define como rumbo del path menos rumbo del vehículo, y el error lateral tiene el sentido contrario. Es la misma ley con otra convención.

**Comprobación de signo.** Con el coche paralelo al path y desplazado a la izquierda (e_ψ = 0, e_y > 0), sale δ < 0. Además, el coche completa la vuelta en todas las velocidades probadas.

#### 3.2 Riesgo de integración

`errorLateral` ahora devuelve una segunda salida (`tang`, el rumbo del path). Las llamadas existentes, que piden una sola salida (`ECT(k) = errorLateral(...)` en `simularE3`), siguen funcionando. **Riesgo:** si el profesor evalúa con su propia versión de `errorLateral`, Stanley se quedaría sin `psi_ref`. Para evitarlo se puede mover ese cálculo a una función propia (p. ej. `errorStanley.m`). *[Decidir y justificar.]*

### 4. Ajuste de ganancias de Stanley

Barrido a 10 m/s, simulado en Octave con los mismos `.m`. Reproduce los valores de MATLAB con k = 2 (0,08 / 1,09 m) y k = 5 (0,06 / 1,05 m).

| k [1/s] | k_s = 0,5 | k_s = 1 | k_s = 3 |
|---|---|---|---|
| 1 | 0,117 / 1,109 | 0,120 / 1,111 | 0,132 / 1,111 |
| 2 | 0,081 / 1,088 | 0,083 / 1,090 | 0,089 / 1,088 |
| 3 | 0,069 / 1,076 | 0,070 / 1,074 | 0,074 / 1,076 |
| 5 | 0,059 / 1,046 | 0,060 / 1,048 | 0,062 / 1,058 |
| 8 | 0,054 / 1,025 | 0,055 / 1,026 | 0,056 / 1,031 |

*(error medio / máximo, en m)*

**Resultado.**
- Al subir k, el error medio baja a menos de la mitad (de 0,12 a 0,05 m), pero el máximo apenas cambia (de 1,11 a 1,03 m).
- k_s casi no influye a estas velocidades: con v_x ≈ 10 m/s, sumarle de 0,5 a 3 m/s cambia poco el denominador. Su función es evitar volantazos a baja velocidad, no ajustar la respuesta en carrera.

**Elección:** k = 5 1/s y k_s = 1 m/s. *(Opinión de diseño: k = 8 mejora poco y no se ha comprobado la robustez frente a ruido ni retardos, que la simulación no incluye.)*

### 5. Comparación Pure Pursuit frente a Stanley

Datos de MATLAB (Stanley con k = 5, k_s = 1).

| v_set | PP: medio / máx. [m] | Stanley: medio / máx. [m] | Vuelta PP / Stanley [s] |
|---|---|---|---|
| 7 m/s (25 km/h) | 0,10 / 0,60 | 0,03 / 0,14 | 30,0 / 30,2 |
| 8 m/s (29 km/h) | 0,10 / 0,62 | 0,03 / 0,11 | 26,3 / 26,4 |
| 9 m/s (32 km/h) | 0,10 / 0,63 | 0,03 / 0,30 | 23,4 / 23,5 |
| 10 m/s (36 km/h) | 0,10 / 0,61 | 0,06 / 1,05 | 21,1 / 21,3 |

*[Añadir figura: e_y(t) de los dos controladores superpuestos a 8 y a 10 m/s, con δ(t) debajo.]*

#### 5.1 Diagnóstico del pico de Stanley a 10 m/s

Simulación de diagnóstico en Octave (mismo código, registrando δ y a_y = v_x·r):

| | PP 9 | Stanley 9 | PP 10 | Stanley 10 |
|---|---|---|---|---|
| a_y máx. [g] | 1,31 | 1,43 | 1,43 | 1,43 |
| \|δ\| máx. [rad] | 0,26 | 0,50 (satura) | 0,27 | 0,50 (satura) |
| Tiempo con δ saturado (vuelta) | 0 % | 0,1 % | 0 % | 3,1 % |
| Tiempo con δ saturado (±1 s del pico) | 0 % | 1 % | 0 % | 34 % |

- **Dónde ocurre:** el pico de error aparece en la curva más cerrada de la pista (horquilla), con los dos controladores.
- **Por qué (Stanley):** a 10 m/s la aceleración lateral llega a ≈ 1,43 g, cerca del límite que da μ = 1,5. La ley de Stanley supone que el neumático no deriva (hipótesis de la ec. 7). Cuando el neumático se acerca a saturación, el coche gira menos de lo que la ley espera, el error crece, la ley pide aún más volante y δ satura. Las ganancias no pueden corregirlo (sección 4).
- **Descartado como causa principal:** (i) un artefacto de medida: la mayor variación de e entre pasos es de 1,7 cm, sin saltos a la otra rama de la pista; (ii) el desplazamiento del CG hacia el interior por medir en el eje delantero, que es del orden de l_d²/(2R), unos centímetros.
- **Hipótesis inicial corregida:** se pensó que Stanley "llega tarde" por no anticipar la curva. Los datos de 7 a 9 m/s lo desmienten: por debajo del límite de agarre, el pico de Stanley es entre 2 y 5 veces menor que el de PP.

#### 5.2 Interpretación

1. **El error de PP es geométrico y casi independiente de la velocidad** (≈ 0,6 m entre 7 y 10 m/s). PP apunta a un punto L_d por delante y, en curva, la cuerda hacia ese punto recorta la trayectoria. Ese error lo fija la geometría (L_d frente al radio de curva), no la dinámica.
2. **Stanley es mucho más preciso mientras se cumple su hipótesis** (neumático sin deriva): error medio unas 3 veces menor y pico entre 2 y 5 veces menor hasta 9 m/s.
3. **Cerca del límite de agarre se invierte la ventaja**: a 10 m/s el pico de Stanley (1,05 m) supera al de PP (0,61 m). PP, al no realimentar e_y directamente, no "persigue" el error cuando el neumático satura.
4. **El tiempo de vuelta es prácticamente igual** (≤ 0,2 s de diferencia), porque lo fija el control longitudinal, que es el mismo en los dos. A 9 m/s, Stanley ofrece la mitad de desvío por el mismo tiempo.
5. Más realismo físico en la planta (neumático que satura) castiga precisamente al controlador cuya ley ignora ese efecto.

#### 5.3 Limitaciones de estas pruebas

- **Velocidad de giro del volante:** Stanley pide variaciones de δ de hasta ≈ 33 rad/s entre pasos (PP ≈ 12–15 rad/s). Ninguna dirección real llega a eso. Viene, sobre todo, de que ψ_ref cambia a saltos entre segmentos del path discretizado. La planta no limita la velocidad del actuador, así que la comparación favorece a Stanley en este aspecto.
- **Sin ruido ni retardos** en la medida de posición y rumbo. Stanley usa e_ψ directamente y es sensible a ruido en ψ.
- **Una sola pista** y velocidad constante. No se ha probado con un perfil de velocidad.
- **El error se mide en el CG** para los dos controladores, aunque Stanley controle el eje delantero. Es una métrica común y justa para comparar, pero no es la que Stanley minimiza.
- El ajuste y el diagnóstico se hicieron en Octave. Los valores de la tabla 5 se han confirmado en MATLAB.

### 6. Conclusiones y siguiente paso

*[Redacción propia, Juan. Ideas clave: error geométrico de PP frente a límite de agarre de Stanley; elección de controlador según la velocidad a la que se vaya a correr.]*

**Siguientes pasos propuestos:**
- Perfil de velocidad que reduzca v_x antes de la horquilla (a_y ≤ μ·g con margen). Esto es control longitudinal.
- Limitar la velocidad de giro de δ en Stanley, o suavizar ψ_ref (por ejemplo, interpolando la tangente), y repetir la tabla 5.

### Referencias

- Rodríguez Martínez, D. (2026). *P4. Seguimiento de Trayectoria*. Universidad de Málaga.
- Coulter, R. C. (1992). *Implementation of the Pure Pursuit Path Tracking Algorithm* (CMU-RI-TR-92-01).
- Thrun, S., et al. (2006). Stanley: The robot that won the DARPA Grand Challenge. *J. Field Robotics*, 23(9), 661–692, §9.2.
- Hoffmann, G. M., Tomlin, C. J., Montemerlo, M. y Thrun, S. (2007). Autonomous automobile trajectory tracking for off-road driving. *American Control Conference*. *(externa)*
- Ding, Y. *Three Methods of Vehicle Lateral Control: Pure Pursuit, Stanley and MPC*. Medium. *(apoyo divulgativo)*
