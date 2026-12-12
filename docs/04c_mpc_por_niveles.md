# 04c. MPC por niveles

<details>
<summary>Leyenda de símbolos de este documento (clic para abrir)</summary>

| Símbolo | Qué es | Unidad |
|---|---|---|
| $x$ | Estado del modelo interno: $[e_y,\ \dot e_y,\ e_\psi,\ \dot e_\psi]$ | – |
| $e_y$ | Error lateral: distancia del CG al centro de la pista (> 0 a la izquierda). *Dónde estoy* | m |
| $e_\psi$ | Error de orientación $\psi - \psi_{ref}$. *Hacia dónde voy* respecto a la pista | rad |
| $\kappa$ | Curvatura de la pista, $1/R$ (0 en recta) | 1/m |
| $\delta$ | Ángulo de la dirección (> 0 gira a la izquierda) | rad |
| $Q$ | Peso de cada error en el coste (más grande = se corrige más) | – |
| $R$ | Peso del volante en el coste (más grande = volante más suave) | – |
| $S$ | Peso de los cambios de volante $\Delta\delta$ (suavidad) | – |
| $T_s$ | Periodo del MPC: cada cuánto recalcula (`p.mpc.Ts` = 0,05) | s |
| $N$ | Horizonte del MPC en pasos; $N T_s$ = segundos que mira al futuro | – |
| $\Delta\delta_{max}$ | Máxima velocidad de la dirección permitida al MPC (`p.mpc.ddmax`) | rad/s |
| QP | Problema cuadrático: lo que resuelve el MPC en cada $T_s$ | – |
| $a_y$ | Aceleración lateral ($\approx v_x r$), en g | g |
| e medio / e máx | Media y máximo de $\lvert e_y \rvert$ en la vuelta (sin los 2 primeros s) | m |
| $d\delta/dt$ | Velocidad del volante (entre pasos de 2 ms o en ventanas de 50 ms) | rad/s |
| t cálculo | Tiempo que tarda el controlador en cada llamada | ms |

Lista completa, con el nombre de cada variable en el código: [nomenclatura](nomenclatura.md).
</details>

> Fuente de los resultados: `pruebaNivel1_preview.m` … `pruebaNivel4_restricciones.m` y `pruebaMPC_E3.m` (salidas en `matlab/figuras_MPC/`). Modelo que usa el MPC: [Anexo B](anexos/B_deduccion_modelo_errores.md).


## 1. Qué es el MPC y qué añade al LQR

El MPC (control predictivo) usa el mismo modelo interno que el LQR, la bicicleta en errores de [04](04_modelo_propuesto.md) §1. Lo que cambia es cómo decide el volante. Cada $T_s$ = 0,05 s repite cuatro pasos:

1. **Mide** el estado actual $x_0$ (los cuatro errores).
2. **Predice** con el modelo interno cómo evolucionará el coche durante los $N$ pasos siguientes para una secuencia de volantes $\delta_0 \dots \delta_{N-1}$.
3. **Optimiza:** busca la secuencia de volantes con menor coste. No prueba las secuencias una a una. Resuelve un problema de optimización (un QP) que da directamente la mejor.
4. **Aplica solo $\delta_0$** (el primero), tira el resto y vuelve al paso 1 con la medida nueva.

**Ejemplo:** con $N$ = 20 y $T_s$ = 0,05 s, el MPC mira 1 s hacia delante. A 10 m/s son 10 m de pista. Si aplicara los 20 volantes del plan sin volver a medir, iría 1 s en bucle abierto, o sea, a ciegas, y cualquier error del modelo se iría acumulando. Por eso se descarta el resto del plan y se recalcula con la medida nueva. Así el bucle queda cerrado. A esto se le llama horizonte deslizante.

**Relación con el LQR:** el LQR minimiza el mismo tipo de coste (errores² · $Q$ + volante² · $R$), pero con horizonte infinito y sin límites. Por eso se puede resolver una sola vez, antes de correr, y queda una ganancia fija $K$. El MPC usa un horizonte finito de $N$ pasos y lo resuelve de nuevo en cada $T_s$. Si no hay límites y la curvatura no cambia dentro del horizonte, da el mismo volante que el LQR (lo compruebo en el nivel 3).

**Qué añade:**
- **Se anticipa.** Ve la $\kappa$ de los próximos $N$ pasos. El LQR con prealimentación solo usa la $\kappa$ del punto donde está el coche.
- **Conoce los límites al calcular.** Con el LQR calculo $\delta$ y después lo recorto si pasa del tope. Ese $\delta$ recortado ya no es el óptimo, porque el LQR no sabía que había un tope. El MPC mete el tope del volante (y, si quiero, el del agarre) dentro de la optimización, así que la secuencia que da ya los respeta.

**El precio:** resolver un QP cada 0,05 s en vez de una multiplicación $\delta = -Kx$. Por eso el MPC recalcula cada 50 ms y no cada 2 ms como el LQR.

## 2. Nivel 1: previsión de la curva

**Qué quería probar:** que el MPC sepa cómo gira la pista en los $N$ pasos que va a predecir. Hay algo que no controlo y que necesito conocer: $\dot\psi_{ref} = v_x\,\kappa$, lo rápido que gira la pista al avanzar. En el modelo interno entra como una perturbación. El LQR usaba la $\kappa$ del punto donde está el coche. El MPC necesita una $\kappa$ para cada paso del horizonte, $\kappa_0 \dots \kappa_N$.

**Ejemplo:** a 10 m/s, en la curva más cerrada ($R \approx$ 5 m, $\kappa \approx$ 0,2 1/m), la pista gira $\dot\psi_{ref}$ = 10 · 0,2 = 2 rad/s. En la recta, 0.

**Cómo lo implementé:** todo está en `previewCurvatura.m`, que hace tres cosas:
1. **Le pone "kilómetros" a la pista.** A cada punto de la línea central le asigna la distancia $s$ recorrida desde la salida, como si la parametrizara. También guarda la longitud de la vuelta $L$.
2. **Localiza dónde estoy ahora**, como el punto kilométrico en el que te encuentras en una carretera. Proyecta el CG sobre el tramo más cercano de la pista (igual que `erroresSeguimiento`) y obtiene $s_0$.
3. **Calcula los puntos por los que pasaré:** $s_i = s_0 + i\,v_x T_s$, con $i = 0 \dots N$. Después interpola en la tabla $\kappa(s)$ y obtiene $\kappa_i$ en cada uno de esos puntos.

A 10 m/s, con $T_s$ = 0,05 s, cada punto está 0,5 m más adelante que el anterior. Con $N$ = 20 son 21 puntos que cubren 10 m de pista.

Dos detalles:
- La pista es cerrada. Si $s_i$ pasa de $L$ (cruzo la meta), se usa `mod(s_i, L)` para volver a empezar la vuelta.
- Supone $v_x$ constante durante el horizonte, la misma hipótesis que el modelo interno.

| Archivo | Qué hace | Cuándo se ejecuta |
|---|---|---|
| `previewCurvatura.m` | Calcula $s_0$ y las $\kappa_0 \dots \kappa_N$ del horizonte. La primera vez añade a la pista la tabla de $s$ y la longitud $L$ | Cada $T_s$ (cada vez que el MPC recalcula) |
| `prepararPista.m` | El mismo del LQR. Calcula $\psi_{ref}$ y $\kappa$ en cada punto de la pista y suaviza $\kappa$ con una media de 5 puntos | Una vez, la primera vez que se llama al MPC (se guarda en `mem`) |
| `controlLateralMPC.m` | El ciclo del MPC. Llama a `previewCurvatura` y con las $\kappa_i$ monta la perturbación de cada paso, $w_i = v_x\,\kappa_i$. Con `p.mpc.usar_preview = false` copia $\kappa_0$ en todo el horizonte (MPC "sin previsión") | Cada $T_s$ |
| `pruebaNivel1_preview.m` | Comprueba que las $\kappa_i$ caen sobre la curva $\kappa(s)$ de la pista, antes de la curva más cerrada y cruzando la meta | Ensayos |
| `verPistaYCurvatura.m` | Dibuja la pista desde arriba junto a $\kappa(s)$, con los puntos del horizonte en las dos | Ensayos |

**Pruebas y ajustes:**
- **Longitud del horizonte.** Con $N T_s$ = 0,3 s, a 10 m/s el MPC solo vería 3 m, menos que el radio de la curva más cerrada (5 m). Por eso elegí $N$ = 20 y $T_s$ = 0,05 s: 1 s de horizonte, 10 m a 10 m/s. El horizonte tiene que cubrir la curva que viene, no solo el trozo de pista que tengo delante.
- **Con y sin previsión** (8 m/s, MPC completo de los niveles 3 y 4): sin previsión el e máx sube de 0,058 a 0,067 m. La previsión ayuda, pero poco: 9 mm.

**Resultado:** las $\kappa_i$ caen exactamente sobre la curva $\kappa(s)$ de la pista, con error 0, también al cruzar la meta.

![Nivel 1: κ del horizonte sobre κ(s)](figuras/fig_nivel1_preview.png)

![Pista desde arriba y su curvatura](figuras/fig_pista_y_curvatura.png)

**Por qué tiene estas limitaciones:**
- **Supone $v_x$ constante.** Si el coche frena o acelera durante el horizonte, los puntos $s_i$ reales están más cerca o más lejos de lo previsto.
- **Supone que conozco la pista entera de antemano.** En simulación la tengo. En un coche real habría que construirla con los conos detectados, y solo hasta donde llegan los sensores.
- **La $\kappa$ está suavizada** (media de 5 puntos). Es la misma que usa el LQR, así que la comparación es justa.


## 3. Nivel 2: toda la predicción en una fórmula

**Qué quería probar:** para optimizar, el MPC necesita saber cómo cambia el estado futuro con cada volante que elija. La idea es poner los 20 estados futuros de golpe como una función lineal de las incógnitas (los volantes):

$$X = \Phi\,x_0 + \Gamma\,U + \Lambda\,W$$

- $X = [x_1;\ x_2;\ \dots;\ x_N]$ es toda la trayectoria predicha (los 4 errores en cada uno de los $N$ pasos).
- $x_0$ es el estado medido ahora.
- $U = [\delta_0;\ \dots;\ \delta_{N-1}]$ son los $N$ volantes que elige el MPC. Son las incógnitas.
- $W = v_x\,[\kappa_0;\ \dots;\ \kappa_{N-1}]$ es lo que pide la pista. Sale del nivel 1 y es conocida.

**De dónde sale:** el modelo interno dice cómo pasar de un paso al siguiente:

estado siguiente = $A_d$ · estado de ahora + $B_d$ · volante de ahora + $E_d$ · lo que gira la pista

$$x_1 = A_d x_0 + B_d \delta_0 + E_d w_0$$

Sustituyo $x_1$ en la ecuación de $x_2$:

$$x_2 = A_d x_1 + B_d \delta_1 + E_d w_1 = A_d^2 x_0 + A_d B_d \delta_0 + B_d \delta_1 + (\text{términos de } w)$$

Y así sucesivamente hasta $x_N$. Cada $x_i$ queda en función solo de lo que sé ahora ($x_0$ y $W$) y de los volantes.

**Ejemplo con $N$ = 3** (sin los términos de $w$):

$$\begin{bmatrix} x_1 \\ x_2 \\ x_3 \end{bmatrix} = \underbrace{\begin{bmatrix} A_d \\ A_d^2 \\ A_d^3 \end{bmatrix}}_{\Phi} x_0 + \underbrace{\begin{bmatrix} B_d & 0 & 0 \\ A_d B_d & B_d & 0 \\ A_d^2 B_d & A_d B_d & B_d \end{bmatrix}}_{\Gamma} \begin{bmatrix} \delta_0 \\ \delta_1 \\ \delta_2 \end{bmatrix}$$

- $\Phi\,x_0$ es lo que haría el coche sin tocar el volante.
- Cada columna de $\Gamma$ es cómo se propaga un volante al futuro. La primera columna es el efecto de $\delta_0$ en $x_1$, $x_2$ y $x_3$.
- $\Gamma$ es triangular inferior: por encima de la diagonal hay ceros, porque el volante de ahora no cambia el pasado ($\delta_2$ no afecta a $x_1$ ni a $x_2$).
- $\Lambda$ es igual que $\Gamma$, cambiando $B_d$ por $E_d$.

Con $N$ = 20 los tamaños son: $X$ 80×1, $\Phi$ 80×4, $\Gamma$ y $\Lambda$ 80×20.

**Cómo lo implementé:**

| Archivo | Qué hace | Cuándo se ejecuta |
|---|---|---|
| `modeloErrores.m` | El mismo modelo interno del LQR. Da $A_d$, $B_d$ y $E_d$ discretizadas de forma exacta (`expm`) con $T_s$ = 0,05 s. Con un paso tan largo, Euler ya no sería buena aproximación | La primera vez y cada vez que $v_x$ cambia más de 0,1 m/s |
| `matricesPrediccion.m` | Calcula las potencias de $A_d$ y monta $\Phi$, $\Gamma$ y $\Lambda$ por bloques | Igual que `modeloErrores` (se guardan en `mem`) |
| `controlLateralMPC.m` | Guarda $\Phi$, $\Gamma$ y $\Lambda$ y en cada llamada monta $W$ con las $\kappa_i$ del nivel 1. No calcula $X$: se lo pasa al nivel 3, que sustituye la fórmula dentro del coste | Cada $T_s$ |
| `pruebaNivel2_prediccion.m` | Las dos pruebas de abajo | Ensayos |

**Pruebas y ajustes** (`pruebaNivel2_prediccion.m`, 8 m/s):

| Prueba | Qué compara | Diferencia |
|---|---|---|
| (a) | La fórmula frente a aplicar el modelo paso a paso, 20 veces | 4·10⁻¹⁶ (la misma cuenta) |
| (b) | La fórmula frente a `pasoDinamico`, en recta durante 1 s, con $\delta$ = 0,02 rad | 4 mm |
| (b) | Igual, con $\delta$ = 0,1 rad | 2 cm |

- La prueba (a) comprueba que las matrices están bien montadas.
- La (b) mide cuánto se equivoca el modelo interno frente a la planta.
- En la prueba (b) el neumático no satura, así que el error es solo de la linealización y de suponer $v_x$ constante.

**Resultado:** la fórmula reproduce exactamente el modelo interno. Frente a la planta real se equivoca entre 4 mm y 2 cm en zona lineal (más cuanto más volante), sobre todo por suponer $v_x$ constante.

**Por qué tiene estas limitaciones:** la predicción es tan buena como el modelo interno. Es lineal y supone $v_x$ constante. Cuando el neumático satura (horquilla a 8 m/s o más) el modelo se equivoca, y el MPC optimiza sobre una predicción equivocada. Esto se ve en el nivel 3.

> Fuente del método ("batch approach"): Borrelli, Bemporad y Morari (2017), *Predictive Control for Linear and Hybrid Systems*, cap. 8. Bibliografía externa.

## 4. Nivel 3: MPC sin restricciones frente a LQR

**Qué quería probar:** el MPC completo, todavía sin límites. Con la predicción del nivel 2, el MPC busca la secuencia de volantes que hace los errores más pequeños sin mover el volante demasiado, o sea, la de menor coste. Quería comprobar dos cosas: que sin límites da lo mismo que el LQR, y si en la pista mejora algo.

**El coste.** Suma tres cosas a lo largo del horizonte:

$$J = \sum (x_i - x_s\kappa_i)^T Q\,(x_i - x_s\kappa_i) + R\,(\delta_i - u_s\kappa_i)^2 + S\,(\delta_i - \delta_{i-1})^2$$

- Los errores, con peso $Q$ (el mismo que el LQR).
- El volante, con peso $R$ (el mismo que el LQR).
- **Lo nuevo:** los cambios de volante entre un paso y el siguiente, con peso $S$. Con $S = 1/0{,}05^2$ castigo cambios de 0,05 rad cada 50 ms. El LQR no tenía este término.
- En el último paso, $Q$ se cambia por la $P$ de Riccati (la misma del LQR). Resume lo que costaría el resto del camino después del horizonte.

El coste es cuadrático en los volantes $U$. Visto con un solo volante, $J$ tiene forma de parábola, y el mejor volante está justo en el fondo. Con 20 volantes es igual pero en 20 dimensiones, y el fondo se calcula directamente sin probar secuencias. A este problema (coste cuadrático, con o sin límites lineales) se le llama QP. Sin límites, la solución es directa: $U = -H^{-1}f$.

**Por qué penalizo desde el equilibrio y no desde cero.** En una curva de radio constante, el coche bien trazado (con $e_y$ = 0) necesita:
- volante: $\delta = L\kappa$ + subviraje, con $L = l_d + l_t$ = 1,53 m la batalla,
- algo de $e_\psi$: el coche va un poco girado respecto a la pista (el ángulo de deriva).

**Ejemplo** (8 m/s, $R$ = 10 m): hace falta $\delta$ = 0,159 rad (0,153 por geometría + 0,006 por subviraje) y $e_\psi$ = −0,062 rad.

Si $J$ castigara $\delta^2$ y $e_\psi^2$ respecto de cero, el fondo de la parábola no estaría en 0,159 rad, sino un poco por debajo. El MPC preferiría dejar algo de error lateral para ahorrar volante. Es el mismo desvío en curva que tenía el LQR sin prealimentación (N1 del 04b). Por eso el coste mide la distancia al equilibrio de la curva, $x_s\kappa$ y $u_s\kappa$, que es la versión MPC de la prealimentación.

**Cómo lo implementé:**

| Archivo | Qué hace | Cuándo se ejecuta |
|---|---|---|
| `equilibrioCurva.m` | Calcula $x_s$ y $u_s$: el estado y el volante de una curva de $\kappa$ = 1 con $e_y$ = 0 (5 ecuaciones, 5 incógnitas). Para otra curva basta multiplicar por $\kappa$ | La primera vez y cada vez que $v_x$ cambia más de 0,1 m/s |
| `calcularLQR.m` | El mismo del LQR. Aquí solo uso su $P$, para el coste del último paso | Igual que `equilibrioCurva` |
| `construirQP_MPC.m` | Sustituye $X = \Phi x_0 + \Gamma U + \Lambda W$ dentro de $J$ y lo deja en la forma estándar $\tfrac12 U^T H U + f^T U$ | Cada $T_s$ |
| `resolverQP.m` | Resuelve el QP. Sin límites, $U = -H^{-1}f$ | Cada $T_s$ |
| `controlLateralMPC.m` | Aplica solo $\delta_0$ y lo mantiene 50 ms (25 pasos de la planta) | Cada paso (recalcula cada $T_s$) |
| `pruebaNivel3_MPCvsLQR.m` | Prueba de cordura: compara el $\delta_0$ del MPC con el del LQR | Ensayos |
| `pruebaMPC_E3.m` | Simula la E3 a 7, 8, 9 y 10 m/s con PP, Stanley, LQR y MPC | Ensayos |

**Prueba de cordura** (`pruebaNivel3_MPCvsLQR.m`, 9 m/s, $S$ = 0):

| Caso | $\delta_0$ del MPC [rad] | LQR con ff [rad] | Lectura |
|---|---|---|---|
| Curva constante en todo el horizonte | −0,38821 | −0,38821 | Iguales. Sin límites, el MPC es el LQR |
| Recta y curva a 0,4 s, coche sobre la línea | +0,0034 | 0 | El LQR no hace nada. El MPC ya gira porque ve la curva |
| Sin la $P$ al final, $N$ = 5 | −0,351 | −0,388 | Horizonte corto: no coincide |
| Sin la $P$ al final, $N$ = 20 | −0,38821 | −0,38821 | Con horizonte largo coincide igual |

**E3, antes (LQR N4) → después (MPC sin restricciones):**

| v_set | e medio [m] | e máx [m] | δ sat. [%] | $d\delta/dt$ 50 ms [rad/s] |
|---|---|---|---|---|
| 7 m/s | 0,003 → 0,003 | 0,015 → 0,021 | 0 → 0 | 0,5 → 0,5 |
| 8 m/s | 0,003 → 0,004 | 0,027 → 0,058 | 0 → 0 | 2,1 → 0,8 |
| 9 m/s | 0,012 → 0,015 | 0,371 → 0,436 | 3,3 → 0,9 | 8,0 → 1,7 |
| 10 m/s | 0,044 → 0,050 | 1,087 → 1,165 | 6,9 → 3,9 | 15,3 → 2,5 |

Los dos errores medidos con `errorLateral` (no el "error real" del que hablamos antes). La velocidad del volante va en ventanas de 50 ms, porque el MPC cambia $\delta$ a saltos cada 50 ms.

![MPC en la E3 a 8 m/s](figuras/fig_E3_8ms.png)

**Pruebas y ajustes** (8 m/s):
- $T_s$ = 0,02 s y $N$ = 25 (horizonte de 0,5 s): el e máx baja de 0,058 a 0,045 m. Tarda 3,2 ms por llamada.
- $S$ = 0: el mismo error, pero el volante va el doble de rápido (1,5 frente a 0,8 rad/s). $S$ suaviza el volante sin coste en precisión.

**Resultado:**
- El error medio es igual que el del LQR (3–4 mm a 7 y 8 m/s).
- El pico es algo mayor: 0,058 frente a 0,027 m a 8 m/s, en la horquilla.
- El volante va mucho más suave y satura menos a 9 y 10 m/s (3,9 % frente a 6,9 % a 10 m/s).

**Por qué tiene estas limitaciones:**
- **En la horquilla el modelo se equivoca.** Allí el neumático ya satura y el modelo lineal falla. El MPC usa esa predicción durante 1 s, así que la paga más que el LQR.
- **Sin límites, no aporta nada que el LQR no tenga**, salvo la anticipación. Los límites se añaden en el nivel 4.

## 5. Nivel 4: restricciones de volante y de agarre

**Qué quería probar:** ahora añado restricciones y busco la mejor solución que las cumpla. Meto tres límites dentro de la optimización:
- **El tope de la dirección:** $|\delta_i| \le \delta_{max}$ = 0,5 rad.
- **La velocidad máxima de giro de la dirección**, porque no puedo girar infinitamente rápido (no sería realista): $|\delta_i - \delta_{i-1}| \le \Delta\delta_{max} T_s$. Con $\Delta\delta_{max}$ = 3 rad/s son 0,15 rad cada 50 ms.
- **La adherencia del neumático:** la aceleración lateral que predice el modelo no puede pasar de lo que da el agarre, $|v_x r_i| \le \mu_d g$ = 1,43 g.

La diferencia con el LQR es que el LQR calcula $\delta$ y después lo recorto. Aquí el MPC sabe que hay límites y replanifica todo el plan para cumplirlos.

**Cómo lo implementé:**

| Archivo | Qué hace | Cuándo se ejecuta |
|---|---|---|
| `construirQP_MPC.m` | Añade los límites al QP como desigualdades $A_{in}U \le b_{in}$. Con `p.mpc.usar_agarre = true` añade también la de agarre y la holgura $\varepsilon$ | Cada $T_s$ |
| `resolverQP.m` | Resuelve el QP con `quadprog`.| Cada $T_s$ |
| `controlLateralMPC.m` | Pasa los límites a `construirQP_MPC` y, por seguridad, recorta $\delta_0$ al tope | Cada $T_s$ |
| `pruebaNivel4_restricciones.m` | Coche desviado 1 m en recta a 9 m/s. Compara el plan sin límites y recortado después con el plan con límites dentro del QP | Ensayos |
| `pruebaMPC_E3.m` | La E3 a 7–10 m/s. Con `con_agarre = true` añade la fila "MPC + agarre" | Ensayos |

`resolverQP` es el único archivo que necesita una toolbox (la Optimization Toolbox, por `quadprog`). Si no está, el MPC sigue funcionando, pero sin límites. Es un riesgo de integración.

### 5a. Límites del volante

**Resultado en la E3:** dan lo mismo que sin límites (±0,001 m) a todas las velocidades.
- La velocidad máxima no llega a apretar nunca. El peso $S$ del nivel 3 ya hace que el MPC mueva el volante a 2,5 rad/s como mucho (ventanas de 50 ms), por debajo de los 3 rad/s.
- El tope de 0,5 rad sí se toca a 9 y 10 m/s, pero recortar $\delta_0$ después o meter el tope en el QP da prácticamente el mismo volante.
- Con $\Delta\delta_{max}$ = 1 rad/s a 9 m/s, el error es el mismo y el volante ya no toca el tope (0 %).

**Pruebas y ajustes** (`pruebaNivel4_restricciones.m`): 
```
Solver usado: quadprog (ok = 1)
Límite por paso: |delta| <= 0.50 rad, |cambio| <= 0.15 rad (= 3.0 rad/s)

 paso | (A) sin restr. | (A) saturado | (B) con restr.
   0  |     -0.312     |    -0.312    |    -0.150
   1  |     -0.348     |    -0.348    |    -0.300
   2  |     -0.255     |    -0.255    |    -0.300
   3  |     -0.123     |    -0.123    |    -0.200
   4  |     -0.003     |    -0.003    |    -0.078
   5  |     +0.085     |    +0.085    |    +0.028
   6  |     +0.137     |    +0.137    |    +0.101
   7  |     +0.157     |    +0.157    |    +0.142

Máx. cambio entre pasos:  (A) sat. 0.312 rad   (B) 0.150 rad
e_y predicho al final del horizonte: (A) 0.002 m   (B) 0.002 m 
```
- **(A) no cumple la velocidad máxima.** En el primer paso salta de 0 a −0,312 rad en 50 ms, o sea, 6,2 rad/s, el doble de lo permitido. Recortar después no lo arregla: el recorte solo mira el tope de 0,5 rad, y aquí nunca se llega.
- **(B) sí la cumple.** Gira de 0,15 en 0,15 rad (−0,150, −0,300) y nunca cambia más de 0,15 rad por paso.
- **(B) replanifica.** Como empieza a girar más despacio, mantiene −0,300 rad un paso más (en el paso 2, frente a −0,255 de A) para recuperar el retraso.
- **Los dos llegan igual:** $e_y$ = 0,002 m al final del horizonte. Cumplir el límite no cuesta precisión, solo cambia el camino.

### 5b. Límite de agarre

**Por qué tiene que ser una restricción blanda.** En la horquilla a 10 m/s ($\kappa \approx$ 0,2 1/m), la curva pide $a_y = v^2\kappa$ = 10² · 0,2 = 20 m/s² ≈ 2 g. El neumático solo da 1,43 g. Si la restricción fuera dura, ninguna secuencia de volantes la cumpliría y el QP no tendría solución. Por eso dejo pasarse una holgura $\varepsilon \ge 0$ y la castigo mucho en el coste ($\rho\,\varepsilon^2$, con $\rho = 10^4$). El MPC intenta no pasarse, y si no puede, se pasa lo mínimo.

**E3, antes → después** (e máx con `errorLateral`):

| v_set | LQR N4 | MPC con límites de volante | MPC + agarre | δ sat. LQR → MPC → MPC + agarre [%] |
|---|---|---|---|---|
| 7 m/s | 0,015 | 0,021 | 0,021 | 0 → 0 → 0 |
| 8 m/s | 0,027 | 0,058 | 0,058 | 0 → 0 → 0 |
| 9 m/s | 0,371 | 0,436 | 0,374 | 3,3 → 0,9 → 0 |
| 10 m/s | 1,087 | 1,165 | 0,936 | 6,9 → 3,9 → 0 |

**Resultado:**
- A 7 y 8 m/s el agarre no cambia nada, porque la curva nunca pide más de lo que hay.
- A 10 m/s el e máx baja a 0,94 m, frente a 1,09 del LQR y 1,05 de Stanley. El volante deja de tocar el tope (de 3,9 % a 0 %).
- Al limitar $a_y$ en la predicción, el MPC deja de pedir un volante que el neumático no puede dar.
- Pero el error sigue cerca de 1 m. Ningún control lateral crea agarre.

### Tiempo de cálculo

| | Medio [ms] | Máximo [ms] |
|---|---|---|
| Sin límites | 0,2–0,3 | 1–12 |
| Con límites de volante (`quadprog`) | 2,0–2,3 | 5–25 |
| Con agarre (`quadprog`) | 5,0–5,3 | 16–76 |

Medido en MATLAB a 7–10 m/s. El tiempo medio cabe de sobra en los 50 ms de $T_s$. El máximo no siempre: con agarre llega a 76 ms. Casi siempre es la primera llamada, que prepara la pista y la Riccati, o un cambio de $v_x$ que obliga a rehacer el modelo. En simulación no importa, pero en un coche real habría que hacer esa preparación antes de arrancar.

**Por qué tiene estas limitaciones:**
- **En esta pista los límites de volante no se activan**, así que no puedo demostrar con la E3 la ventaja de tenerlos dentro del QP. Haría falta un escenario que los fuerce: una dirección más lenta, una pista más cerrada o ruido en la medida.
- **El límite de agarre es aproximado.** Usa $a_y \approx v_x r$ y un único $\mu_d g$ para el coche entero. No tiene en cuenta que el agarre de cada eje depende de su carga.
- **Solo controla el volante.** Para bajar de verdad el error a 10 m/s habría que frenar antes de la horquilla, o sea, que el MPC decida también $F_x$.

## 6. Conclusiones del MPC y siguiente paso

**Qué ha aportado cada nivel:**

| Nivel | Qué añade | Qué cambia en la pista |
|---|---|---|
| N1 | Previsión de la curva: $\kappa_0 \dots \kappa_N$ | Poco: a 8 m/s el e máx baja de 0,067 a 0,058 m |
| N2 | Toda la predicción en una fórmula | Nada. Es la base para poder optimizar |
| N3 | El MPC completo, sin límites | Sin límites da lo mismo que el LQR. El volante va más suave, pero el pico en la horquilla sube (0,027 → 0,058 m a 8 m/s) |
| N4 | Límites de volante y de agarre | Los de volante no se activan en la E3. El de agarre es lo único que mejora a 10 m/s (1,165 → 0,936 m) y quita la saturación del volante |

**Frente a los demás** (e medio / e máx con `errorLateral`, en m):

| | PP | Stanley | LQR | MPC + agarre |
|---|---|---|---|---|
| 8 m/s | 0,100 / 0,623 | 0,030 / 0,113 | 0,003 / 0,027 | 0,004 / 0,058 |
| 10 m/s | 0,098 / 0,607 | 0,063 / 1,048 | 0,044 / 1,087 | 0,038 / 0,936 |

- **Con agarre (7 y 8 m/s)** el MPC iguala al LQR en error medio, pero no lo mejora. Su pico es algo mayor, porque en la horquilla el modelo lineal ya se equivoca y el MPC confía en él durante 1 s.
- **En el límite (10 m/s)** el MPC con agarre es el de menor error medio y deja de saturar el volante (0 % frente a 6,9 % del LQR). Aun así se va casi 1 m. Pure Pursuit tiene un máximo menor (0,61 m), pero porque se desvía casi lo mismo en todas las curvas: su error medio es más del doble (0,098 frente a 0,038 m).
- **Ningún control lateral crea agarre.** Cuando la curva pide 2 g y el neumático da 1,43 g, el coche se abre en la curva, lo controle quien lo controle.

**Mi opinión:** en esta pista y con esta planta, el MPC lateral no compensa su coste frente al LQR con prealimentación. Es más complejo, depende de `quadprog` y su tiempo de cálculo máximo pasa de los 50 ms. Su ventaja real está en manejar límites, y solo se nota cerca del límite de agarre.

**Siguiente paso:** el resultado del nivel 4 apunta a que lo que falta no es girar mejor, sino llegar más despacio a la horquilla. Un MPC que decida a la vez el volante y $F_x$ podría frenar antes de la curva, y eso sí cambiaría el tiempo de vuelta. Queda como trabajo futuro. La comparativa final de todos los controladores está en [06](05_validacion_resultados.md).