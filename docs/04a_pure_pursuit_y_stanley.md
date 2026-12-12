# 04a. Línea base: Pure Pursuit y Stanley

<details>
<summary>Leyenda de símbolos de este documento (clic para abrir)</summary>

| Símbolo | Qué es | Unidad |
|---|---|---|
| $e_y$ | Error lateral: distancia del CG al centro de la pista (> 0 a la izquierda). *Dónde estoy* | m |
| $e_\psi$ | Error de orientación $\psi - \psi_{ref}$. *Hacia dónde voy* respecto a la pista | rad |
| $\delta$ | Ángulo de la dirección (> 0 gira a la izquierda) | rad |
| $\delta_{max}$ | Tope de la dirección (`p.delta_max` = 0,5) | rad |
| $v_x$ | Velocidad longitudinal del coche | m/s |
| $L_d$ | PP: distancia de anticipación, $L_{d0} + k_{Ld} v_x$ (`p.Ld0`, `p.kLd`) | m |
| $L$ | Batalla: $l_d + l_t$ | m |
| $\alpha$ (PP) | PP: ángulo entre el coche y el punto objetivo. *No* es la deriva del neumático | rad |
| $k,\ k_s$ | Stanley: ganancia del error lateral y suavizado a baja velocidad (`p.k_st`, `p.ks_st`) | – |
| e medio / e máx | Media y máximo de $\lvert e_y \rvert$ en la vuelta (sin los 2 primeros s) | m |
| $d\delta/dt$ | Velocidad del volante (entre pasos de 2 ms o en ventanas de 50 ms) | rad/s |
| δ sat. | % del tiempo con el volante en el tope | % |

Lista completa, con el nombre de cada variable en el código: [nomenclatura](nomenclatura.md).
</details>


## 1. Montaje de las pruebas

| Elemento | Valor | Origen |
|---|---|---|
| Planta | `pasoDinamico` (bicicleta dinámica, neumático lineal con saturación), sin modificar | P2 / P4 (base de la asignatura) |
| Simulador | `simularE3`; solo cambia la llamada al PI (`controlVelocidadSimple`, ver `01b` §4.5) | P4 (base de la asignatura) |
| Pista | `generarPista(3.0)`: carril de 3 m de ancho | P4 (base de la asignatura) |
| Paso de integración | `p.dt = 0.002` s | Live Script |
| Control longitudinal | PI de velocidad (`p.Kp_v = 800`, `p.Ki_v = 200`), consigna constante `p.v_set` | P4 |
| Estado inicial | Primer punto de la pista, orientado hacia el segundo, `vx = 0,5·v_set` | P4 |
| Saturación de dirección | `p.delta_max = 0.5` rad (≈ 29°) | Elección propia |
| Neumático | `p.mu_d = 1.425`, `p.mu_t = 1.5`, `Cad = 35000`, `Cat = 50000` N/rad | P2 |

**Métrica.** `hist.ect` es el error lateral del **CG** respecto a la línea central (`errorLateral(z(1), z(2), centro)`, > 0 a la izquierda). Se dan su media en valor absoluto, su máximo en valor absoluto y el tiempo de vuelta.

**Organización del código.** La ley de cada controlador está en su propio archivo con la misma firma `[delta, mem] = f(est, path, p, mem)`:

- `controlLateralPP.m`: Pure Pursuit de la P4 (sin cambios en la ley).
- `controlLateralStanley.m`: Stanley (sección 3).
- `controlLateral.m`: selector. `simularE3` sigue llamando a `controlLateral`, así que la interfaz original no cambia.

## 2. Línea base: Pure Pursuit

Ley (Coulter, 1992, y P4): δ = atan(2L·sin α / L_d), con L_d = `p.Ld0 + p.kLd·vx` (`Ld0 = 2` m, `kLd = 0,3` s). Particularidad de la P4: el punto de referencia es el **CG** (`est.X`, `est.Y`), no el eje trasero del PP clásico.

**Qué quería probar:** el comportamiento del Pure Pursuit a diferentes velocidades y con diferentes configuraciones de $L_d$ (look-ahead). En cada paso se traza el arco de circunferencia que va desde el CG hasta el punto objetivo, y la dirección se ajusta para seguir ese arco. Como se recalcula en cada paso, es el arco que seguiría el coche si nada cambiara. La idea es probar primero con una distancia fija y luego hacer que dependa de la velocidad, de forma que a mayor velocidad miro más lejos y a menor velocidad más cerca.

**Pruebas y ajustes:** al probar distintas $L_d$ aparecen sobreoscilaciones al tratar de seguir la trayectoria, y dependen mucho de $L_d$. Con una $L_d$ pequeña el coche busca el punto, se pasa y tiene que volver a corregir.

![Pure Pursuit oscilando con L_d pequeña](figuras/PP_oscilacion_Ld_pequena.png)

**Por qué tiene estas limitaciones:**
- **Recorta las curvas.** Al tener el punto objetivo lejos, la cuerda que va del coche a ese punto pasa por dentro de la curva. Stanley y el LQR lo evitan porque miden el error donde está el coche, no en un punto lejano.
- **No ve la deriva.** Los cálculos se hacen con un modelo cinemático, pero `pasoDinamico` sí tiene deriva en las ruedas. Si en una curva el neumático satura, el controlador no lo sabe y no aplica ninguna corrección.

**Resultado:** en la gráfica vemos el error lateral a diferentes velocidades en la pista de la E3. Entre 7 y 10 m/s el error máximo se queda en unos 0,6 m y apenas cambia con la velocidad, porque es un error geométrico. Sin embargo, a 11 m/s el error máximo ya pasa de 1 m respecto del centro de la pista.

Conviene separar los dos errores. El error positivo es el coche recortando la curva más cerrada, y por eso no varía mucho con la velocidad, porque el coche recorta más o menos igual a todas las velocidades. El que sí cambia es el negativo, que es el coche yéndose hacia el exterior al salir de la curva. Empieza a crecer a 9–10 m/s y a 11 m/s se dispara (−1,15 m). Esto pasa por la saturación de los neumáticos: el coche no gira lo que el PP pide y se acaba abriendo sin conseguir seguir la trayectoria.

![Error lateral de PP a varias velocidades](figuras/PP_ey_vs_v.png)

*Figura: bucle con `simularE3` y `q.elegir_modelo = 1` para `vs = [7 8 9 10 11]`, guardada en `docs/figuras/PP_ey_vs_v.png`.*


## 3. Stanley

Ley (Thrun et al., 2006, §9.2, ec. 7, con el término $k_s$ de Hoffmann et al., 2007):

$$
\delta = -\,e_\psi \;-\; \arctan\!\left(\frac{k\, e_{y,f}}{k_s + v_x}\right), \qquad |\delta| \le \delta_{max}
$$

**Qué quería probar:** si un controlador que corrige el error donde está el coche, y no en un punto lejano, deja de recortar las curvas. Stanley mira el eje delantero y suma dos correcciones. Una corrige hacia dónde apunta el coche ($e_\psi$) y la otra corrige lo desplazado que está ($e_y$). Con $k$ elijo cuánto peso le doy al error lateral, y $k_s$ evita volantazos a baja velocidad.

**Cómo lo implementé** (`controlLateralStanley.m`):

| Paso | Qué hace |
|---|---|
| Punto de referencia | El eje delantero: $X_f = X + l_d\cos\psi$, $Y_f = Y + l_d\sin\psi$ |
| Errores | `errorLateral(Xf, Yf, path)` me da $e_y$ y la dirección de la pista $\psi_{ref}$ |
| Corrección de rumbo | `-e_psi`. Si el morro apunta a la izquierda, giro a la derecha |
| Corrección lateral | `-atan(k·e_y/(k_s + vx))`. Si estoy a la izquierda, giro a la derecha |
| Tope | $\pm\delta_{max}$ |

**Signos.** En Thrun (2006) los dos términos llevan signo +, porque allí los errores se definen al revés. Es la misma ley con otra convención. Lo comprobé con el coche paralelo a la pista y desplazado a la izquierda: sale $\delta < 0$, gira a la derecha, que es lo correcto.

**Cambio en el código base:** la función original de `errorLateral` solo devolvía el error lateral $e_y$. Stanley necesita también la dirección de la pista $\psi_{ref}$, así que le añadí una segunda salida: `[e_y, psi_ref] = errorLateral(x, y, path)`. Las llamadas que ya existían, como la de `simularE3`, piden solo la primera salida y siguen funcionando igual.

**Riesgo de integración:** si se usa la versión original de `errorLateral`, Stanley se queda sin $\psi_{ref}$ y falla.

**Pruebas y ajustes:** Realicé un barrido de diferentes ganancias para observar si se mejoraba el comportamiento variando $k$ y $k_s$ a una velocidad fija de 10 m/s:

| k [1/s] | k_s = 0,5 | k_s = 1 | k_s = 3 |
|---|---|---|---|
| 1 | 0,117 / 1,109 | 0,120 / 1,111 | 0,132 / 1,111 |
| 2 | 0,081 / 1,088 | 0,083 / 1,090 | 0,089 / 1,088 |
| 3 | 0,069 / 1,076 | 0,070 / 1,074 | 0,074 / 1,076 |
| 5 | 0,059 / 1,046 | 0,060 / 1,048 | 0,062 / 1,058 |
| 8 | 0,054 / 1,025 | 0,055 / 1,026 | 0,056 / 1,031 |

*(error medio / máximo, en m)*

- Al subir $k$ el error medio baja a menos de la mitad (de 0,12 a 0,05 m), pero el máximo apenas cambia (de 1,11 a 1,03 m). Por tanto ajustando ganancias no arreglo el pico de la parte negativa.
- $k_s$ casi no influye a 10 m/s, porque sumar 0,5–3 al denominador cambia poco. Sirve a baja velocidad, no en carrera.
- Me quedo con $k$ = 5 y $k_s$ = 1. Subir a $k$ = 8 mejora poco y no he probado cómo se comporta con ruido o retardos.

**Por qué tiene estas limitaciones:**
- **Supone que el neumático no deriva**, igual que el PP. A 10 m/s, en la horquilla, la aceleración lateral llega a 1,43 g, justo el límite del eje delantero ($\mu_d$ = 1,425), que es el que satura primero. El neumático satura y el coche gira menos de lo que la ley espera. El error crece, Stanley pide todavía más volante y el volante se va al tope.
- **Lo que pensé al principio y era falso:** al contrario que el PP, Stanley corrige el error que tiene en ese momento y no se anticipa a la curva. Pensaba que por eso aparecía el pico. Sin embargo, si fuese así también se vería a otras velocidades, y no ocurre: de 7 a 9 m/s el pico de Stanley es más pequeño que el del PP (0,14 m frente a 0,60 m a 7 m/s). Por eso se descarta esta causa. El problema aparece solo cuando el neumático satura.

![Error lateral de Stanley a varias velocidades](figuras/ST_ey_delta_vs_v.png)

Se observa cómo Stanley tiene un error positivo mucho menor que el PP porque no recorta en las curvas. En cambio, el error negativo (el coche abriéndose hacia fuera) aparece antes y es mayor que en el PP: −0,30 m a 9 m/s y −1,05 m a 10 m/s, frente a −0,08 y −0,27 m del PP. A 10 m/s los neumáticos saturan, el error crece y Stanley pide cada vez más volante hasta llegar al máximo de 0,5 rad, donde se queda pegado casi medio segundo. Justo después aparece el pico de error.

## 4. Comparación Pure Pursuit frente a Stanley

Datos de MATLAB, Stanley con $k$ = 5 y $k_s$ = 1.

| v_set | PP: medio / máx. [m] | Stanley: medio / máx. [m] | Vuelta PP / Stanley [s] |
|---|---|---|---|
| 7 m/s | 0,10 / 0,60 | 0,03 / 0,14 | 30,0 / 30,2 |
| 8 m/s | 0,10 / 0,62 | 0,03 / 0,11 | 26,3 / 26,4 |
| 9 m/s | 0,10 / 0,63 | 0,03 / 0,30 | 23,4 / 23,5 |
| 10 m/s | 0,10 / 0,61 | 0,06 / 1,05 | 21,1 / 21,3 |

**Resultado:**
- **Stanley es mucho más preciso mientras el neumático no satura.** Hasta 9 m/s tiene unas 3 veces menos error medio y un pico entre 2 y 5 veces menor.
- **A 10 m/s se da la vuelta.** El pico de Stanley (1,05 m) supera al del PP (0,61 m). El PP no persigue el error lateral directamente, así que cuando el neumático satura no se pone a pedir más volante.
- **El tiempo de vuelta es casi igual** (0,2 s de diferencia como mucho), porque lo marca el control de velocidad, que es el mismo en los dos.
- Que la planta sea más realista (neumático que satura) castiga justo al controlador que ignora ese efecto.

## 5. Limitaciones de estas pruebas

- **Velocidad de giro del volante:** el volante de Stanley vibra. Si mido el cambio de δ entre pasos de 2 ms, llega a unos 33 rad/s (el PP a 12–15 rad/s), velocidades impensables para una dirección real. Pero si lo mido en ventanas de 50 ms baja a 1–2 rad/s. Esto quiere decir que el volante va y viene muy rápido con saltos muy pequeños, que en 50 ms se compensan. La causa es que $\psi_{ref}$ da saltos al pasar de un segmento de la pista al siguiente. La planta no limita la velocidad de giro del volante, así que en la simulación no pasa nada, pero en un coche real sería un problema grave.
- **Sin ruido ni retardos** en los sensores. Stanley usa $e_\psi$ directamente, así que el ruido en $\psi$ le afectaría.
- **Una sola pista y velocidad constante.** El perfil de velocidad lo pruebo después, en [04d](04d_perfil_velocidad.md).
- **El error se mide en el CG** para los dos, aunque Stanley controla el eje delantero. Es justo para comparar, pero no es lo que Stanley intenta minimizar.


## 6. Conclusiones y siguiente paso

- El PP tiene un error de unos 0,6 m que casi no cambia con la velocidad, porque recorta las curvas. Es un error geométrico dado por la distancia $L_d$.
- Stanley no recorta y es mucho más preciso, siempre y cuando el neumático no sature (unas 3 veces menos error medio hasta 9 m/s).
- Cerca del límite de agarre Stanley es peor. El volante llega al tope y el coche se abre más que con el PP (−1,05 m frente a −0,27 m a 10 m/s).
- Ninguno de los dos sabe que el neumático deriva ni ve la curva que viene. Por eso el siguiente paso es un controlador con modelo del coche, el LQR (04b).

**Posibles mejoras a implementar:**
- Incluir un perfil de velocidad que reduzca v_x antes de la horquilla (a_y ≤ μ·g con margen). Esto es control longitudinal. Hecho en [04d](04d_perfil_velocidad.md).
- Limitar la velocidad de giro de δ en Stanley.

## Referencias

- Rodríguez Martínez, D. (2026). *P4. Seguimiento de Trayectoria*. Universidad de Málaga.
- Coulter, R. C. (1992). *Implementation of the Pure Pursuit Path Tracking Algorithm* (CMU-RI-TR-92-01).
- Thrun, S., et al. (2006). Stanley: The robot that won the DARPA Grand Challenge. *J. Field Robotics*, 23(9), 661–692, §9.2.
- Hoffmann, G. M., Tomlin, C. J., Montemerlo, M. y Thrun, S. (2007). Autonomous automobile trajectory tracking for off-road driving. *American Control Conference*. *(externa)*
- Ding, Y. *Three Methods of Vehicle Lateral Control: Pure Pursuit, Stanley and MPC*. Medium. *(apoyo divulgativo)*
