# 04b. Control lateral LQR, nivel a nivel

<details>
<summary>Leyenda de símbolos de este documento (clic para abrir)</summary>

| Símbolo | Qué es | Unidad |
|---|---|---|
| $x$ | Estado del modelo interno: $[e_y,\ \dot e_y,\ e_\psi,\ \dot e_\psi]$ | – |
| $e_y$ | Error lateral: distancia del CG al centro de la pista (> 0 a la izquierda). *Dónde estoy* | m |
| $e_\psi$ | Error de orientación $\psi - \psi_{ref}$. *Hacia dónde voy* respecto a la pista | rad |
| $\dot e_y,\ \dot e_\psi$ | Lo rápido que crecen los errores ($\dot e_\psi = r - \dot\psi_{ref}$) | m/s, rad/s |
| $\psi_{ref}$ | Dirección de la pista en el punto más cercano | rad |
| $\kappa$ | Curvatura de la pista, $1/R$ (0 en recta) | 1/m |
| $\dot\psi_{ref} = v_x\kappa$ | Perturbación: lo rápido que gira la pista al avanzar. La impone la pista, no el control | rad/s |
| $r$ | Velocidad de guiñada: lo rápido que gira el coche sobre sí mismo | rad/s |
| $v_x$ | Velocidad longitudinal del coche | m/s |
| $\delta$ | Ángulo de la dirección (> 0 gira a la izquierda) | rad |
| $\delta_{max}$ | Tope de la dirección (`p.delta_max` = 0,5) | rad |
| $Q$ | Peso de cada error en el coste (más grande = se corrige más) | – |
| $R$ | Peso del volante en el coste (más grande = volante más suave) | – |
| $K$ | Ganancia del LQR: $\delta = -K x + \delta_{ff}$ | – |
| $P$ | Lo que me cuesta el futuro. Sale de la ecuación de Riccati y de ella sale $K$ | – |
| $\delta_{ff}$ | Prealimentación: volante que pide la curva aunque no haya error (N2) | rad |
| $A, B$ · $A_d, B_d$ | Matrices del modelo lineal, continuo y discreto | – |
| $dt$ | Paso de integración de la planta (`p.dt` = 0,002) | s |
| e medio / e máx | Media y máximo de $\lvert e_y \rvert$ en la vuelta (sin los 2 primeros s) | m |
| $d\delta/dt$ | Velocidad del volante (entre pasos de 2 ms o en ventanas de 50 ms) | rad/s |
| δ sat. | % del tiempo con el volante en el tope | % |
| $a_y$ | Aceleración lateral ($\approx v_x r$), en g | g |
| $k_1 \dots k_4$ | Las cuatro componentes de $K$: ganancia de $e_y$, $\dot e_y$, $e_\psi$ y $\dot e_\psi$ | – |
| $J$ | Coste que minimiza el LQR: errores² · $Q$ + volante² · $R$, sumado en el tiempo | – |
| $K_v$ | Gradiente de subviraje: volante extra por cada m/s² de aceleración lateral | rad/(m/s²) |
| $e_{\psi,ss}$ | $e_\psi$ que tiene el coche en una curva aunque la siga perfecto (por la deriva) | rad |
| $L$ | Batalla: $l_d + l_t$ | m |

Lista completa, con el nombre de cada variable en el código: [nomenclatura](nomenclatura.md).
</details>

> Tabla de todos los niveles: [`figuras/tabla_niveles.md`](figuras/tabla_niveles.md).

> El modelo interno (bicicleta en errores) está en [`04_modelo_propuesto.md`](04_modelo_propuesto.md) §1. La comparativa y el cierre del LQR, en [`05`](05_validacion_resultados.md) §1–2.

## 0. Qué es el LQR y cómo lo uso

El LQR (regulador lineal cuadrático) es un método de control que aquí uso como controlador lateral. La idea es medir cuánto se ha desviado el coche de la pista y girar el volante para corregirlo. No mira solo la distancia a la línea, sino cuatro errores a la vez:

- ¿Cuánto estoy desplazado de la línea? → $e_y$
- ¿A qué velocidad me acerco o me alejo de la línea? → $\dot e_y$
- ¿Cuánto está torcido el morro respecto a la línea? → $e_\psi$
- ¿A qué velocidad se está torciendo? → $\dot e_\psi$

Con esto la fórmula general queda:

$$
\delta = -\left(k_1\, e_y + k_2\, \dot e_y + k_3\, e_\psi + k_4\, \dot e_\psi\right) + \delta_{ff} = -K x + \delta_{ff}, \qquad |\delta| \le \delta_{max}
$$

Las ganancias $k$ no las elijo a mano. Las calcula MATLAB a partir del modelo del coche (cómo responde al volante) y de los pesos $Q$ y $R$. $Q$ dice cuánto me importa ir pegado a la línea y $R$ cuánto me importa mover poco el volante. MATLAB busca las $k$ que hacen más pequeño el coste total $J$, que suma los errores al cuadrado multiplicados por $Q$ y el volante al cuadrado multiplicado por $R$. Por eso se dice que es un control óptimo. O sea, el resultado es óptimo para el modelo y los pesos que yo le doy, no para el coche real.

A esto se le añade un extra para las curvas, $\delta_{ff}$ (prealimentación). Cuando el coche toma una curva tiene que girar el volante aunque vaya perfecto, porque es la propia curva la que lo pide y no un error. Este valor sale de la curvatura de la pista $\kappa$ y de la velocidad. Lo añado a partir del nivel 2. En los niveles 0 y 1, $\delta_{ff} = 0$.

Se implementa en dos fases:
1. **Antes de correr:** le doy a MATLAB el modelo del coche y los valores de $Q$ y $R$, y obtengo las cuatro ganancias $K$. En los niveles 0 a 2 lo hago con `dlqr` a la velocidad de consigna. En el N3 lo hago a mano y en el N4 para muchas velocidades.
2. **Mientras corre:** en cada paso el controlador mide los cuatro errores y aplica la fórmula de arriba para obtener el ángulo de volante.

> Nota sobre la métrica: `simularE3` mide el error con `errorLateral`, que da saltos al pasar de un tramo de la pista al siguiente (lo explico en el N0). Por eso en las tablas uso el "error real", medido con `erroresSeguimiento` sobre la pista interpolada (lo calcula `ensayoNivelesLQR.m`).

## 1. Nivel 0: LQR mínimo

**Qué quería probar:** el LQR más sencillo posible, para ver qué falla y tener una base con la que comparar. Obtengo las $k$ con el modelo de bicicleta en errores del documento 04 §1, con sus tres simplificaciones: ángulos pequeños, neumático lineal y velocidad constante. Mido dónde estoy respecto a la línea, tomo los cuatro errores, los junto y aplico la fórmula. Todavía sin el extra de la curvatura, solo errores y ganancias ($\delta_{ff} = 0$).

**Cómo lo implementé:**

| Archivo | Qué hace | Cuándo se ejecuta |
|---|---|---|
| `gananciaLQR_Euler.m` | Pide el modelo a `modeloEuler` y calcula $K$ con `dlqr` | Una vez, antes de correr |
| `modeloEuler.m` | Monta las matrices $A$ y $B$ de la bicicleta en errores a $v_x = v_{set}$, las discretiza con Euler ($A_d = I + A\,dt$, $B_d = B\,dt$) y define $Q$ y $R$ | Una vez, antes de correr |
| `controlLateral.m` | Selector. Con `p.elegir_modelo = 3` llama al LQR. `simularE3` sigue llamando a esta función, así que la interfaz original no cambia | En cada paso |
| `controlLateralLQR_niveles.m` | Elige el nivel con `p.lqr.nivel` (aquí 0) | En cada paso |
| `controlLateralLQR_N0.m` | La ley del nivel 0. La primera vez calcula $K$ y la guarda en `mem`. Después mide los errores, aplica $\delta = -Kx$ y satura a $\pm\delta_{max}$ | En cada paso |
| `errorLateral.m` | Función ya utilizada antes con la segunda salida que añadí para Stanley. Da $e_y$ y la dirección $\psi_{ref}$ del segmento de pista más cercano | En cada paso |
| `simularE3_conDelta.m` | Copia de `simularE3` que además guarda $\delta$ y $a_y$ para las gráficas. El simulador original no se toca | Ensayos |
| `ensayoNivelesLQR.m` | Simula todos los niveles a 7, 8, 9 y 10 m/s y genera las figuras y `tabla_niveles.md` | Ensayos |

**Cómo mido los cuatro errores** (dentro de `controlLateralLQR_N0.m`):
- $e_y$ y $\psi_{ref}$ salen de `errorLateral`.
- $e_\psi = \psi - \psi_{ref}$, ajustado a $[-\pi, \pi]$.
- $\dot e_y = v_y + v_x\, e_\psi$.
- $\dot e_\psi = r$. Esto supone que la pista es recta ($\kappa = 0$).

**Pesos (regla de Bryson):** divido cada error por lo máximo que estoy dispuesto a aceptar.
- $Q = \mathrm{diag}(1/0{,}1^2,\ 1,\ 1/0{,}1^2,\ 1)$: acepto unos 0,1 m de $e_y$ y 0,1 rad de $e_\psi$.
- $R = 1/\delta_{max}^2$: puedo usar el volante hasta el tope.
- A 7 m/s sale $K \approx [4{,}5\ \ 0{,}25\ \ 4{,}3\ \ 0{,}26]$.

**Resultado a 7 m/s:** el coche sigue muy bien la pista. El error real máximo es de 0,017 m, unas 8 veces menos que Stanley (0,134 m). Pero el volante va a tirones, con correcciones muy bruscas. Llega a cambiar a 162 rad/s y toca el tope el 0,5 % del tiempo.

![e_y y δ del nivel 0 a 7 m/s](figuras/N0_7ms.png)

![Detalle del volante del nivel 0: el "peine"](figuras/N0_delta_7ms.png)

**Pruebas a más velocidad:**

| v_set | e máx real [m] | δ sat. [%] | máx dδ/dt [rad/s] |
|---|---|---|---|
| 7 m/s | 0,017 | 0,5 | 162 |
| 8 m/s | 0,077 | 1,5 | 168 |
| 9 m/s | 0,463 | 3,8 | 176 |
| 10 m/s | 1,196 | 7,5 | 175 |

A 9 y 10 m/s el error se dispara, igual que en Stanley, porque $a_y$ llega a 1,43 g y el neumático satura. Eso es una limitación del modelo (neumático lineal), no del ajuste del controlador. Los tirones del volante están a todas las velocidades.

**Por qué tiene estas limitaciones:**
- **El volante a tirones viene de la medida, no del controlador.** `errorLateral` da la dirección del segmento más cercano. La pista es una poligonal, así que $\psi_{ref}$ es constante en cada segmento y da un salto al pasar al siguiente. $e_\psi$ salta igual, y el LQR lo multiplica por $k_3 \approx 4{,}3$ (Stanley lo multiplicaba por 1). 162 rad/s en un paso de 2 ms es un salto de 0,32 rad de golpe, más de la mitad del tope. Los saltos son más grandes en las curvas cerradas, porque ahí la dirección cambia más de un segmento a otro.
- **$\dot e_\psi = r$ solo vale en recta.** En una curva bien trazada el coche gira con $r = v_x\kappa$ aunque vaya perfecto. El controlador lo lee como un error y mete volante en contra de la curva.

**Qué aprendí:** suavizar $\delta$ a la salida taparía el síntoma y añadiría retraso. Lo correcto es medir bien los errores, que es lo que hago en el nivel 1. La $K$ y la ley no cambian.

## 2. Nivel 1: errores medidos sobre la pista interpolada

**Qué quería probar:** si los tirones del volante del nivel 0 se van midiendo bien los errores, sin tocar nada más. La $K$, los pesos y la ley $\delta = -Kx$ son los mismos. Solo cambia cómo obtengo $x$.

**Cómo lo implementé:**

| Archivo | Qué hace | Cuándo se ejecuta |
|---|---|---|
| `controlLateralLQR_N1.m` | La ley del nivel 1. Igual que la del N0, pero los errores los pide a `erroresSeguimiento` en vez de a `errorLateral` | En cada paso |
| `prepararPista.m` | Recorre cada punto de la pista y guarda por un lado $\psi_{ref}$, hacia dónde apunta la pista en ese punto (usando el punto anterior y el siguiente), y por otro lado $\kappa$, cuánto gira la pista por metro. Después suaviza $\kappa$ con una media de 5 puntos | Una vez, la primera vez que se llama (se guarda en `mem`) |
| `erroresSeguimiento.m` | Busca en qué tramo de la pista está el coche e interpola $\psi_{ref}$ y $\kappa$ entre los dos puntos del tramo, para obtener un rumbo suave y sin escalones. Además calcula los cuatro errores | En cada paso |
| `gananciaLQR_Euler.m`, `modeloEuler.m` | Los mismos del N0. La $K$ no cambia | Una vez, antes de correr |
| `controlLateral.m`, `controlLateralLQR_niveles.m` | Los mismos selectores, ahora con `p.lqr.nivel = 1` | En cada paso |

**Cómo mido ahora los cuatro errores** (dentro de `erroresSeguimiento.m`):
- $e_y$: distancia del CG al tramo más cercano, con signo (> 0 a la izquierda).
- $e_\psi = \psi - \psi_{ref}$, con $\psi_{ref}$ interpolado. Ya no salta al cambiar de tramo.
- $\dot e_y = v_y + v_x\, e_\psi$, igual que en el N0.
- $\dot e_\psi = r - v_x\kappa$. Ya no es $r$. Le resto lo que gira la propia pista, así que en una curva bien trazada vale 0.

Las derivadas salen de $v_y$ y $r$, que están en el estado del coche. No derivo numéricamente, porque eso amplificaría cualquier pequeño salto.

**Resultado a 7 m/s:** los tirones desaparecen. El volante pasa de cambiar a 162 rad/s a solo 4 rad/s, ya no toca el tope y su pico en la horquilla baja a 0,32 rad (antes llegaba a 0,5).

![e_y y δ del nivel 1 a 7 m/s](figuras/N1_7ms.png)

![Detalle de 1 s del volante: niveles 0, 1 y 2](figuras/zoom_delta_N0_N1_N2.png)

**Pruebas a más velocidad** (comparado con el N0):

| v_set | e máx real N0 → N1 [m] | δ sat. N0 → N1 [%] | máx dδ/dt N0 → N1 [rad/s] |
|---|---|---|---|
| 7 m/s | 0,017 → 0,047 | 0,5 → 0,0 | 162 → 4 |
| 8 m/s | 0,077 → 0,039 | 1,5 → 0,0 | 168 → 3 |
| 9 m/s | 0,463 → 0,323 | 3,8 → 3,2 | 176 → 13 |
| 10 m/s | 1,196 → 1,047 | 7,5 → 6,8 | 175 → 23 |

**Lo que pensé al principio y era falso:** pensaba que al quitar los tirones el error también bajaría. A 7 m/s pasa lo contrario: el error máximo sube de 0,017 a 0,047 m. Los tirones del N0 estaban "ayudando" en la horquilla, porque metían volante de más, pero con un volante imposible de mover en un coche real. De 8 m/s en adelante el N1 ya es mejor (a 8 m/s, 0,039 frente a 0,077 m).

**Por qué tiene estas limitaciones:**
- **Necesita error para girar.** Si todos los errores son 0, $\delta = -K \cdot 0 = 0$. O sea, las ruedas se quedarían rectas en la curva. Para girar, el coche tiene que estar un poco desviado, y así el controlador "fabrica" el volante que pide la curva. Por eso queda un error permanente en cada curva, mayor cuanto más cerrada es. Esto se soluciona en el nivel 2 con la prealimentación.
- **A 9 y 10 m/s el neumático sigue saturando** ($a_y$ = 1,43 g). Medir mejor no crea agarre.

**Qué aprendí:** el problema del N0 era la medida y no el controlador. Con la misma $K$, midiendo bien, el volante se mueve 40 veces más despacio.



## 3. Nivel 2: prealimentación por curvatura

**Qué quería probar:** dar el giro de la curva por adelantado para no depender solo de los errores. La ley queda:

$$
\delta = -Kx + \delta_{ff}
$$

La primera parte solo corrige si el coche se sale. La segunda marca lo que pide la curva sin esperar a que haya error. Es lo mismo que pasa con un control proporcional: sin ayuda, siempre necesita un poco de error para dar una salida distinta de 0.

**Cómo lo implementé:**

| Archivo | Qué hace | Cuándo se ejecuta |
|---|---|---|
| `controlLateralLQR_N2.m` | La ley del nivel 2. Igual que la del N1, pero además calcula $\delta_{ff}$ con la curvatura $\kappa$ del punto donde está el coche y se lo suma | En cada paso |
| `erroresSeguimiento.m` | El mismo del N1. Ahora uso también su segunda salida, $\kappa$ | En cada paso |
| `prepararPista.m`, `gananciaLQR_Euler.m`, `modeloEuler.m` y los selectores | Los mismos del N1, con `p.lqr.nivel = 2`. La $K$ no cambia | Igual que en el N1 |

**De dónde sale $\delta_{ff}$** (Rajamani, 2012, cap. 3). Busco el volante que hace que, en una curva de $\kappa$ constante, el coche vaya con $e_y = 0$. Tiene tres partes:

$$
\delta_{ff} = \underbrace{L\kappa}_{\text{geometría}} + \underbrace{K_v v_x^2 \kappa}_{\text{subviraje}} + \underbrace{k_3\, e_{\psi,ss}}_{\text{lo que ya pone el LQR}}
$$

1. **$L\kappa$ (Ackermann):** lo que giraría el volante si las ruedas no derraparan nada. Es pura geometría, como una bici a paso de peatón.
2. **$K_v v_x^2\kappa$ (subviraje):** $v_x^2\kappa$ es la aceleración lateral. Para hacer fuerza lateral las ruedas tienen que derivar, y como el eje delantero tiene menos rigidez ($C_d < C_t$) deriva más. Hay que girar un poco más para compensarlo.
3. **$k_3\, e_{\psi,ss}$:** en una curva, aunque el coche vaya perfecto, el morro no apunta exactamente en la dirección de la pista, porque el coche va un poco "de lado" (ángulo de deriva). Ese $e_{\psi,ss}$ no es un error, pero el LQR lo ve como error y ya mete volante por él. Este término le quita al $\delta_{ff}$ lo que ya pone la realimentación, para no contarlo dos veces.

**Por qué $\delta_{ff}$ sale negativo a 7 m/s.** Con números, $\delta_{ff} \approx -1{,}16\,\kappa$, al revés que la curva. No es un fallo. Por ejemplo, en una curva de 10 m de radio la física pide 0,158 rad de volante. En la curva el morro no apunta justo hacia donde va la pista, porque el coche va un poco de lado. El LQR ve ese ángulo como un error y por su cuenta ya mete 0,274 rad, que es demasiado. Por eso $\delta_{ff}$ quita lo que sobra (−0,116 rad) y el total queda en los 0,158 rad que pide la curva.

**Resultado a 7 m/s:** el error real máximo baja de 0,047 m (N1) a 0,005 m. El volante se mueve todavía más suave (2,4 rad/s) y no satura.

![e_y y δ del nivel 2 a 7 m/s](figuras/N2_7ms.png)

A simple vista $\delta(t)$ casi no cambia respecto al N1. El volante que necesita la curva lo marca la física, no el controlador. Lo que cambia es que ahora la realimentación no necesita que el coche se desvíe para fabricarlo.

**Pruebas: con y sin $\delta_{ff}$ a la misma velocidad** (N1 frente a N2):

| v_set | e máx real N1 → N2 [m] | δ sat. N1 → N2 [%] | máx dδ/dt N1 → N2 [rad/s] |
|---|---|---|---|
| 7 m/s | 0,047 → 0,005 | 0,0 → 0,0 | 4,0 → 2,4 |
| 8 m/s | 0,039 → 0,027 | 0,0 → 0,0 | 3,3 → 3,4 |
| 9 m/s | 0,323 → 0,371 | 3,2 → 3,3 | 12,8 → 14,3 |
| 10 m/s | 1,047 → 1,087 | 6,8 → 6,9 | 22,7 → 23,7 |

- A 7 m/s el error se divide entre 9. A 8 m/s mejora menos (de 0,039 a 0,027 m), porque $a_y$ ya llega a 1,41 g y el neumático está cerca de saturar.
- A 9 y 10 m/s el N2 es incluso un poco peor que el N1. $\delta_{ff}$ se calcula con el neumático lineal. Cuando el neumático satura, el volante que pide la fórmula ya no es el correcto, y el coche se abre igual.

**Por qué tiene estas limitaciones:**
- **$\delta_{ff}$ es tan bueno como el modelo.** Supone neumático lineal y velocidad constante. Fuera de la zona lineal no ayuda.
- **El error que mide `simularE3` ya no sirve.** Con `errorLateral` la gráfica de $e_y$ muestra una banda de 0 a 0,015 m, pero el volante está limpio, así que no es el coche. Por eso en todas las tablas uso el error real.

**Qué aprendí:** la realimentación sola siempre necesita algo de error para girar en una curva. Si le doy por adelantado lo que pide la curva, el error en zona lineal casi desaparece (0,005 m a 7 m/s). Pero esa ayuda viene del modelo, así que cerca del límite de agarre no sirve.


## 4. Nivel 3: Riccati a mano

**Qué quería probar:** ver cómo salen los valores de $K$ sin usar `dlqr`, para entender qué hace por dentro. Si lo hago bien, el coche tiene que hacer exactamente lo mismo que en el N2.

**Qué busca el LQR.** El LQR busca las $k$ que hacen más pequeño el coste

$$
J = \sum \left( x^T Q\, x + R\,\delta^2 \right)
$$

O sea, suma en el tiempo los errores al cuadrado multiplicados por $Q$ y el volante al cuadrado multiplicado por $R$. Las mejores $k$ son las que hacen $J$ más pequeño.

**Cómo lo implementé:**

| Archivo | Qué hace |
|---|---|
| `riccatiNivel3.m` | Calcula $K$ a mano, guarda cómo cambia en cada vuelta del bucle y la compara con `dlqr`. Lo repite con $R$ 100 veces más grande |
| `calcularLQR.m` | El mismo cálculo, en una función que usa el controlador |
| `controlLateralLQR_N3.m` | Igual que el N2, pero la $K$ sale de `calcularLQR` en vez de `dlqr` |

**Los pasos:**
1. Primera estimación: $P = Q$. $P$ es lo que me cuesta el futuro. Al principio solo cuento los errores.
2. Aplico las fórmulas. La primera calcula $K$ a partir de $P$. La segunda actualiza $P$ con esa $K$.
   $$K = (R + B_d^T P B_d)^{-1} B_d^T P A_d \qquad P = Q + A_d^T P (A_d - B_d K)$$
   Cada vuelta mira un paso más hacia el futuro, y así obtengo una $K$ un poco mejor.
3. Repito hasta que los valores de $K$ no cambian.

![Convergencia de K en Riccati](figuras/N3_convergencia_riccati.png)

**Resultado (7 m/s):**

| Caso | $K = [k_1\ k_2\ k_3\ k_4]$ | Diferencia con `dlqr` | Vueltas hasta que $K$ no cambia |
|---|---|---|---|
| $R$ de Bryson | [4,49  0,248  4,26  0,258] | 1·10⁻¹³ | 357 |
| $R$ × 100 | [0,50  0,018  1,07  0,024] | 2·10⁻¹⁴ | 687 |

- Sale la misma $K$ que con `dlqr`. La diferencia es un error de redondeo.
- En la pista E3 los resultados son idénticos a los del N2.
- Si el volante es 100 veces más "caro" ($R$ × 100), las $k$ bajan mucho ($k_1$ unas 9 veces). El controlador mueve menos el volante y corrige más despacio.

**Qué aprendí:** `dlqr` no es una caja negra. Hace este bucle hasta que $K$ deja de cambiar. Además, el controlador ya no necesita la Control System Toolbox.

## 5. Nivel 4: gain scheduling

**Qué quería probar:** en los niveles anteriores obtengo $K$ una sola vez y a una sola velocidad ($v_{set}$). Pero el modelo del coche cambia con la velocidad, así que una $K$ calculada a 7 m/s no es la mejor a 10 m/s. En el N4, en vez de eso, la obtengo para muchas velocidades y la voy adaptando según la velocidad varía. Esto se conoce como gain scheduling y hago lo mismo con la prealimentación $\delta_{ff}$.

**Cómo lo implementé:**

| Archivo | Qué hace | Cuándo se ejecuta |
|---|---|---|
| `controlLateralLQR_N4.m` | Llama a `controlLateralLQR.m`, que es la versión final del LQR | En cada paso |
| `controlLateralLQR.m` | La primera vez prepara la pista y la tabla. Después, en cada paso, mide los errores, busca en la tabla la $K$ y la $\delta_{ff}$ de la velocidad actual (interpolando entre las dos más cercanas) y aplica $\delta = -Kx + \delta_{ff}$ | En cada paso |
| `tablaGananciasLQR.m` | Calcula $K$ y la prealimentación para velocidades de 2 a 16 m/s, cada 0,5 m/s | Una vez, antes de correr |
| `modeloErrores.m` | El mismo modelo de bicicleta en errores, pero para cualquier velocidad y pasado a tiempo discreto de forma exacta (`expm`) en vez de con Euler | Una vez por cada velocidad de la tabla |
| `gananciasNivel4.m` | Dibuja cómo cambian las $k$ con la velocidad | Análisis |

Desde aquí, el nivel 4 es el que usa el selector por defecto si no se indica `p.lqr.nivel`.

**Cuánto cambia $K$ con la velocidad:**

![K y prealimentación frente a la velocidad](figuras/N4_gain_scheduling.png)

| $v_x$ | $K = [k_1\ k_2\ k_3\ k_4]$ |
|---|---|
| 4 m/s | [4,61  0,19  3,80  0,20] |
| 7 m/s | [4,51  0,25  4,25  0,26] |
| 10 m/s | [4,46  0,28  4,73  0,28] |
| 14 m/s | [4,43  0,31  5,36  0,29] |

- $k_1$ casi no cambia. $k_3$ (la del rumbo) sube con la velocidad: a más velocidad, un morro torcido me saca antes de la pista, así que hay que corregirlo con más fuerza.
- En las velocidades de la E3 (6,5 a 10 m/s), $k_1$ cambia un 1 % y las demás entre un 11 y un 16 %.

**Resultado en E3:** prácticamente igual que el N2 y el N3 (la misma tabla de errores, y $d\delta/dt$ cambia como mucho 0,1 rad/s).

![e_y y δ del nivel 4 a 7 m/s](figuras/N4_7ms.png)

Es lo esperado. En la E3 el control de velocidad mantiene $v_x$ casi constante, y a 7 m/s la $K$ de la tabla y la $K$ fija del N2 son casi iguales.

**Por qué tiene estas limitaciones:**
- **Solo se nota si la velocidad cambia.** Al incorporar el perfil de velocidad, sí se podría notar el efecto en los ajustes de las ganancias y permitiría sacarle un mayor partido. Sin embargo, manteniendo una velocidad constante no aporta nada.
- **No arregla la saturación del neumático.** El modelo sigue teniendo neumático lineal. A 9 y 10 m/s sigue igual que el N2.

**Qué aprendí:** el gain scheduling no mejora el resultado en la E3, pero deja el controlador preparado para incorporarle el perfil de velocidad.


## 6. Conclusiones del LQR y siguiente paso

**Qué ha aportado cada nivel:**

| Nivel | Qué añade | Qué arregla |
|---|---|---|
| N0 | LQR mínimo, $K$ fija | Base de comparación. Sigue bien la pista pero el volante va a tirones |
| N1 | Medir los errores sobre la pista interpolada | Los tirones: de 162 a 4 rad/s |
| N2 | Prealimentación $\delta_{ff}$ | El error en curva: de 0,047 a 0,005 m a 7 m/s |
| N3 | Calcular $K$ a mano (Riccati) | Nada en la pista. Sirve para entender de dónde sale $K$ |
| N4 | $K$ según la velocidad | Nada en la E3. Prepara el controlador para velocidad variable |

**Frente a PP y Stanley (7 m/s, LQR N4):**

| | PP | Stanley | LQR |
|---|---|---|---|
| e máx real [m] | 0,595 | 0,134 | 0,005 |
| máx $d\delta/dt$ [rad/s] | 15 | 32 | 2,4 |

- En zona lineal (7 y 8 m/s) el LQR es el más preciso y el que mueve el volante más suave.
- A 10 m/s el LQR es peor que el PP (1,09 m frente a 0,60 m) y parecido a Stanley (1,05 m). El coche llega a 1,43 g y el neumático satura. El LQR se calcula con neumático lineal, así que ahí su modelo ya no vale. El PP aguanta mejor porque no persigue el error lateral y no pide más volante cuando el neumático satura.

**Lo que le falta al LQR:**
- **Solo mira el presente.** Usa la curvatura del punto donde está el coche, no la de la curva que viene.
- **No conoce los límites.** El tope del volante lo aplico después, recortando $\delta$. El LQR no lo tiene en cuenta al calcular, y tampoco sabe nada del agarre.

**Siguiente paso: el MPC (04c).** El MPC usa el mismo modelo, pero en cada paso mira la curva que viene y resuelve un problema de optimización que puede incluir los límites del volante y del agarre. Lo que quiero comprobar es si eso mejora algo cerca del límite, partiendo de la base de que ningún controlador lateral puede crear agarre.
