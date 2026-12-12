# 04d. Perfil de velocidad

<details>
<summary>Leyenda de símbolos de este documento (clic para abrir)</summary>

| Símbolo | Qué es | Unidad |
|---|---|---|
| $s$ | Distancia recorrida desde la salida ("punto kilométrico" de la pista) | m |
| $\kappa$ | Curvatura de la pista en cada punto, $\kappa = 1/R$ | 1/m |
| $R$ | Radio de la curva | m |
| $\mu$ | Coeficiente de agarre (uso el del eje delantero, $\mu_d$ = 1,425) | – |
| $\eta$ | Rendimiento: parte del agarre que me permito usar en curva | – |
| $v_{max}$ | Tope de velocidad en recta | m/s |
| $a_{fren}$ | Deceleración que planifico al frenar | m/s² |
| $a_{acc}(v)$ | Aceleración que me da el motor a la velocidad $v$ | m/s² |
| $t_{ant}$ | Anticipación: cuánto miro hacia delante al consultar el perfil | s |
| $v_{ref}$ | Consigna de velocidad que recibe el PI | m/s |

Lista completa, con el nombre de cada variable en el código: [nomenclatura](nomenclatura.md).
</details>

## 1. Qué es el perfil de velocidad y por qué lo necesito

**El perfil de velocidad es una tabla que me dice a qué velocidad ir en cada punto de la pista.** Hasta ahora el PI de velocidad seguía una consigna fija, `p.v_set`, en toda la vuelta.

Con una velocidad fija tengo un problema en los dos sentidos:
- **En la curva más cerrada voy al límite.** A 8 m/s ya uso 1,41 g de los 1,43 g que da el neumático, y a 9–10 m/s el coche se abre (0,4 m y 1,1 m de error con el LQR, ver [04c](04c_mpc_por_niveles.md) §5b).
- **En recta me quedo corto.** El coche podría ir mucho más rápido, pero la consigna fija no le deja.

Ningún control lateral crea agarre, así que la solución no está en el volante sino en la velocidad que elijo en cada punto. Corro donde se puede y freno a la velocidad necesaria para minimizar el error en los puntos críticos. En definitiva mantengo los controladores laterales y solo cambio la consigna de $v$.

## 2. Cómo lo construyo

Lo calculo **una sola vez, antes de correr**, porque la pista se conoce. Tiene que cumplir tres cosas:
1. No ir más rápido de lo que permite el agarre en cada punto.
2. Frenar a tiempo antes de cada curva.
3. No pedir más aceleración de la que me da el motor.

Lo hago en tres pasos, uno por cada condición.

### Paso 1: el límite físico en curva

En una curva el coche necesita una aceleración lateral $a_y = v^2/R$, y el neumático solo da $\mu g$ antes de deslizar:

$$\frac{v^2}{R} \le \mu\, g$$

El primer término es la aceleración que necesita el coche en la curva y el segundo el máximo agarre que tengo antes de que deslice. Como $1/R = \kappa$, que ya tenía calculada en `prepararPista.m` (la misma del LQR y del MPC), y añadiendo un rendimiento $\eta$ al agarre por si acaso, despejo la velocidad máxima a la que puedo ir según la curva que tenga delante:

$$v_{curva}(s) = \sqrt{\frac{\eta\, \mu\, g}{|\kappa(s)|}}$$

En recta $\kappa \approx 0$ y la fórmula da una velocidad enorme, así que la corto en $v_{max}$.

**Ejemplo:** en la curva más cerrada $R \approx$ 5 m. Con $\eta$ = 0,85: $v = \sqrt{0{,}85 \cdot 1{,}425 \cdot 9{,}81 \cdot 5} \approx$ **7,7 m/s**. En recta lo corto en $v_{max}$.

**Por qué $\eta$ < 1:** el control lateral necesita algo de margen para corregir. Si uso el 100 % del agarre, cualquier error lo saca de la trazada.

### Paso 2: frenar a tiempo

Frenar no es inmediato: lleva una cierta distancia. Para pasar de $v_1$ a $v_2$ con una deceleración $a$:

$$d = \frac{v_1^2 - v_2^2}{2\,a}$$

Aquí hago una **pasada hacia atrás**: recorro la pista al revés para saber dónde empezar a frenar. En cada punto me quedo con la velocidad más baja entre la del paso 1 y la que me permite llegar frenando al punto siguiente:

$$v(i) = \min\left(v(i),\ \sqrt{v(i+1)^2 + 2\, a_{fren}\, \Delta s}\right)$$

Se ejecuta en un bucle de `i` desde el final hasta el principio.

**Ejemplo:** para pasar de 16 a 7,7 m/s con $a_{fren}$ = 12 m/s² necesito $d = (16^2 - 7{,}7^2)/(2 \cdot 12) \approx$ **8 m** antes de la horquilla. Con 6 m/s² serían 16 m.

**Por qué $a_{fren}$ = 12 m/s² y no el máximo** (unos 14,3 m/s² con todo el agarre, $(\mu_d F_{zd} + \mu_t F_{zt})/m$): empecé con 6 m/s² por si el PI no seguía una frenada fuerte. En el §4 compruebo que sí la sigue, así que subo a 12 y dejo un pequeño margen. Los frenos (5000 N) no limitan: limita el agarre.

### Paso 3: no acelerar más de lo que da el motor

Igual que no puedo frenar de inmediato, tampoco puedo acelerar de inmediato. Lo limita lo que me da el motor, menos las resistencias:

$$a_{acc}(v) = \frac{F_{x,drive,max} - F_{aero}(v) - F_{rod}}{m}$$

Hago una **pasada hacia delante**, igual que la de atrás pero con $a_{acc}(v)$:

$$v(i+1) = \min\left(v(i+1),\ \sqrt{v(i)^2 + 2\, a_{acc}(v(i))\, \Delta s}\right)$$

**Ejemplo:** a 8 m/s, $a_{acc} = (2500 - 43 - 50)/230 \approx$ 10,5 m/s². Para volver de 7,7 a 16 m/s después de la horquilla necesito unos 10 m.

### Cómo lo usa el coche en cada paso

Una vez calculado, en cada paso de simulación `velocidadPerfil.m`:
1. Busca dónde estoy en la pista ($s_0$), proyectando el CG sobre el tramo más cercano, igual que en `previewCurvatura` del MPC.
2. Mira lo que voy a recorrer en los próximos $t_{ant}$ = 0,4 s y se queda con la velocidad más baja. Así aviso al PI antes de la frenada, porque tarda en reaccionar.

| Archivo | Qué hace | Cuándo se ejecuta |
|---|---|---|
| `perfilVelocidad.m` | Los tres pasos. Devuelve $v(s)$ y, para la gráfica, solo el paso 1 | Una vez, antes de correr |
| `velocidadPerfil.m` | Busca $s_0$ y da la consigna $v_{ref}$ con anticipación $t_{ant}$ | Cada paso de simulación |
| `simularE3_perfil.m` | `simularE3` con un solo cambio: la consigna del PI sale del perfil y no de `p.v_set` | E3 |
| `simularE5_perfil.m` | Lo mismo en E5, consultando el perfil con la posición **estimada** por el EKF | E5 |
| `demoPerfilVelocidad.m` | Ensayo: dibuja el perfil, corre E3 con velocidad fija y con perfil y saca la tabla | Ensayos |

**Riesgo de integración:** ninguno con la planta. No toco `pasoDinamico` ni los `simularE*`, los simuladores con perfil de velocidad son archivos aparte. Los ajustes van en `p.perfil` (`eta`, `v_max`, `a_fren`, `t_ant`) y, si no están, se usan los valores por defecto.

## 3. Resultados en E3

Ajustes finales (elegidos en el §4): $\eta$ = 0,85, $v_{max}$ = 25 m/s, $a_{fren}$ = 12 m/s², $t_{ant}$ = 0,4 s. Control lateral: MPC (funciona igual con los otros tres). Pista de 213 m, $\kappa_{max}$ = 0,199 1/m tras suavizar ($R \approx$ 5 m; la curva exacta tiene $R$ = 4,9 m).

![Curvatura y perfil de velocidad](figuras/PV1_perfil.png)

La línea gris punteada es el paso 1 (solo el límite de curva). La azul es el perfil final: frena antes de la horquilla y acelera después según lo que da el motor. En las rectas no llega a los 25 m/s: empieza a frenar antes.

| Caso | t vuelta [s] | $e_y$ máx [m] | $a_y$ máx [m/s²] |
|---|---|---|---|
| $v$ fija 7 m/s | 30,21 | 0,02 | 10,7 (1,09 g) |
| $v$ fija 8 m/s | 26,46 | 0,06 | 13,8 (1,41 g) |
| Perfil inicial ($v_{max}$ 16, $a_{fren}$ 6) | 14,66 | 0,03 | 12,8 (1,30 g) |
| **Perfil final** ($v_{max}$ 25, $a_{fren}$ 12) | **12,51** | **0,02** | 12,5 (1,27 g) |

![E3 con velocidad fija y con perfil](figuras/PV2_E3_perfil.png)

![Pista coloreada por velocidad](figuras/PV3_pista_velocidad.png)

**Resultado:**
- **La vuelta baja de 30,2 a 12,5 s** frente a 7 m/s fija (−59 %), y de 26,5 a 12,5 s frente a 8 m/s (−53 %).
- **El error no empeora:** 2,2 cm de máximo, como a 7 m/s fija (2 cm) y menos que a 8 m/s fija (6 cm).
- **La aceleración lateral baja** respecto a 8 m/s fija (1,27 g frente a 1,41 g), porque en la horquilla voy a 7,7 m/s y no a 8.

## 4. Pruebas y ajustes

**Qué quería ver:** hasta dónde puedo llevar cada ajuste del perfil antes de que el control lateral deje de seguir la pista. Cambio un parámetro cada vez y dejo los otros en el valor base ($\eta$ = 0,85, $a_{fren}$ = 6 m/s², $v_{max}$ = 16 m/s, $t_{ant}$ = 0,4 s). E3 con MPC. Salida completa: `matlab/figuras_perfil/barrido_perfil.txt`.

**Criterio de "salirse":** la pista mide 3 m y el coche unos 1,2 m de ancho, así que con $e_y$ ≈ 0,9 m ya tocaría conos.

| Parámetro | Valor | t vuelta [s] | $e_y$ máx [m] | $a_y$ máx [g] |
|---|---|---|---|---|
| $\eta$ | **0,85** | 14,66 | 0,028 | 1,31 |
| | 0,90 | 14,61 | 0,042 | 1,40 |
| | 0,95 | 14,56 | 0,087 | 1,48 |
| | 1,00 | 14,52 | 0,158 | 1,54 |
| $a_{fren}$ [m/s²] | **6** | 14,66 | 0,028 | 1,31 |
| | 8 | 14,59 | 0,025 | 1,31 |
| | 10 | 14,55 | 0,027 | 1,32 |
| | 12 | 14,53 | 0,027 | 1,33 |
| | 14 | 14,51 | 0,030 | 1,34 |
| $v_{max}$ [m/s] | **16** | 14,66 | 0,028 | 1,31 |
| | 20 | 13,35 | 0,025 | 1,27 |
| | 25 | 13,00 | 0,024 | 1,26 |
| | 30 | 12,99 | 0,024 | 1,26 |
| $t_{ant}$ [s] | 0,2 | 14,50 | 0,068 | 1,40 |
| | **0,4** | 14,66 | 0,028 | 1,31 |
| | 0,6 | 14,83 | 0,026 | 1,27 |

En negrita, el valor base.

**Conclusiones:**
- **$v_{max}$ es lo que más tiempo gana** (−11 %) y no empeora el error. Por encima de 25 m/s no cambia nada: las rectas son demasiado cortas.
- **$a_{fren}$ se puede subir casi al límite del agarre** sin perder precisión: el PI sí sigue la frenada.
- **$\eta$ y $t_{ant}$ no compensan:** ganan muy poco tiempo y multiplican el error.

**Qué elijo:** $v_{max}$ = 25 m/s y $a_{fren}$ = 12 m/s². Resultado: **12,51 s y 2,2 cm**.

**E5 con perfil:** ya con los ajustes iniciales de E3 ($v_{max}$ = 16) el coche se sale, porque con el ruido del GPS no sabe exactamente dónde empieza la curva. Por eso en E5 uso ajustes más conservadores ($\eta$ = 0,7, $t_{ant}$ = 0,6 s, $v_{max}$ = 11 m/s).

## 5. Ampliación: E5 a tres vueltas

**Qué quería probar:** hasta ahora el coche conoce la pista desde el principio. En la competición no: primero tiene que descubrirla. ¿Puede aprenderla en la primera vuelta y usarla para ir más rápido en las siguientes?

**Qué hice** (`simularE5_vueltas.m`, E5 sin obstáculo). Es como cuando un piloto reconoce un circuito nuevo:
- **Vuelta 1, reconocimiento:** sin mapa no puedo calcular el perfil, así que voy despacio y a velocidad fija (6 m/s). Mientras, voy apuntando por dónde paso (la posición que estima el EKF). Eso es mi mapa.
- **Vuelta 2:** con ese mapa ya calculo el perfil de velocidad, con los ajustes prudentes de E5 ($v_{max}$ = 11 m/s).
- **Vuelta 3:** si en la vuelta 2 me desvié poco, me atrevo a ir más rápido en las rectas: subo $v_{max}$ a 14 m/s.

| Vuelta | t vuelta [s] | $e_y$ máx real [m] |
|---|---|---|
| 1 · Reconocimiento (6 m/s) | 34,6 | 0,60 |
| 2 · Perfil sobre el mapa ($v_{max}$ 11) | 20,1 | 1,02 |
| 3 · Más rápido en recta ($v_{max}$ 14) | **16,3** | 1,10 |
| Referencia: pista conocida, mismos ajustes que la vuelta 3 | 16,1 | 0,83 |

![E5 a tres vueltas](figuras/E5_tres_vueltas.png)

**Qué aprendí:**
- **El coche "aprende" bien la pista:** su mapa se separa de la línea central solo 7 cm de media.
- **No conocer la pista cuesta muy poco:** la vuelta 3 tarda solo 0,2 s más que si conociera la pista desde el principio.
- **El límite es el error:** en la vuelta 3 el coche se desvía hasta 1,1 m, cerca de los conos. Por eso no sigo subiendo la velocidad.

> Salida completa: `matlab/figuras_E5/salida_E5_tres_vueltas.txt`.

## 6. Qué aprendí y siguiente paso

**Resultado:** con el mismo control lateral, el perfil reduce la vuelta un 59 % (de 30,2 a 12,5 s) sin empeorar el error (2 cm). Ningún cambio del control lateral (LQR, MPC con agarre) había bajado el tiempo de vuelta: como mucho reducía el error.

**Mi opinión:** un control lateral más sofisticado ayuda a seguir mejor la trazada, pero el verdadero cuello de botella estaba en la velocidad a la que se recorría la pista. Sin perfil, ningún controlador mejoraba el tiempo de vuelta: con la misma consigna, todos tardaban lo mismo (a 8 m/s, entre 26,3 s el PP y 26,5 s el LQR y el MPC). El PP es incluso un poco más rápido, porque al recortar las curvas recorre menos distancia.

**Limitaciones:**
- **El límite de agarre es aproximado:** uso $a_y = v^2\kappa$ con un único $\mu$ y no tengo en cuenta que al frenar en curva el agarre lateral disminuye (elipse de fricción).
- **La pista se conoce de antemano** en E3 y E5. Solo en la ampliación de tres vueltas el coche la descubre.
- **Los ajustes son a mano** ($\eta$, $a_{fren}$, $t_{ant}$) y valen para esta pista.

**Siguiente paso:** que el MPC decida a la vez el volante y la velocidad ($F_x$), en lugar de tener el perfil y el control lateral por separado.

