# 05. Validación y resultados

<details>
<summary>Leyenda de símbolos de este documento (clic para abrir)</summary>

| Símbolo | Qué es | Unidad |
|---|---|---|
| $e_y$ | Error lateral: distancia del CG al centro de la pista (> 0 a la izquierda). *Dónde estoy* | m |
| $\delta$ | Ángulo de la dirección (> 0 gira a la izquierda) | rad |
| $v_x$ | Velocidad longitudinal del coche | m/s |
| $Q$ | Peso de cada error en el coste (más grande = se corrige más) | – |
| $R$ | Peso del volante en el coste (más grande = volante más suave) | – |
| $K$ | Ganancia del LQR: $\delta = -K x + \delta_{ff}$ | – |
| $a_y$ | Aceleración lateral ($\approx v_x r$), en g | g |
| $\mu$ | Coeficiente de agarre del neumático (nominal 1,5) | – |
| $C_\alpha$ | Rigidez lateral del neumático | N/rad |
| e medio / e máx | Media y máximo de $\lvert e_y \rvert$ en la vuelta (sin los 2 primeros s) | m |
| $d\delta/dt$ | Velocidad del volante (en ventanas de 50 ms) | rad/s |
| rms $d\delta/dt$ | Velocidad media del volante en la vuelta, contando igual girar a izquierda o a derecha: $\sqrt{\frac{1}{N}\sum \dot\delta_i^2}$. Más pequeña = volante más tranquilo | rad/s |
| δ sat. | % del tiempo con el volante en el tope | % |
| t cálculo | Tiempo que tarda el controlador en cada llamada | ms |

Lista completa, con el nombre de cada variable en el código: [nomenclatura](nomenclatura.md).
</details>

> Aquí junto los resultados de todo el proyecto: comparo los cuatro controladores laterales, pongo a prueba el LQR final, lo llevo a E5 y resumo el perfil de velocidad. El detalle de cada método está en `04a`–`04d`.

## 0. Cómo mido

Las medidas se toman bajo las mismas condiciones para todos los modelos, se evalúan las mismas velocidades, misma adherencia, mismo monoplaza y misma pista para todos. Esto facilita mucho la forma en la que se analizan los resultados para ver las mejoras que conlleva meter controladores más complejos. 
La única excepción es §2, donde cambio el modelo y la adherencia a propósito para probar la robustez del controlador. 

- **Prueba:** E3 autocross, vuelta completa, a 7, 8, 9 y 10 m/s. Quito los 2 primeros segundos (arranque).
- **Error:** el de `errorLateral` (distancia del CG a la línea central). En §1 todos los controladores salen del mismo script (`pruebaMPC_E3`), así que se miden igual.
- **Volante:** mido $d\delta/dt$ en ventanas de 50 ms. Entre pasos de 2 ms el MPC parece brusco porque cambia δ a saltos cada 50 ms.
- **rms del volante:** es la velocidad media del volante en toda la vuelta. Se usa la rms (raíz de la media de los cuadrados) y no la media normal porque, si el volante gira a +2 rad/s y luego a −2 rad/s, la media daría 0 aunque se haya movido. Además, al elevar al cuadrado, los tirones bruscos pesan más. Cuanto más pequeña, más tranquilo va el volante.

## 1. Los cuatro controladores en E3

**Recursos:** [fig_E3_8ms](figuras/fig_E3_8ms.png) · `matlab/figuras_MPC/salida_pruebaMPC_E3.txt` y `salida_pruebaMPC_E3_agarre.txt`. Figuras de detalle de PP, Stanley y LQR: [C1 trayectoria](../matlab/figuras_comparativa/C1_trayectoria_8ms.png) · [C3 error 8 m/s](../matlab/figuras_comparativa/C3_error_8ms.png) · [C4 volante](../matlab/figuras_comparativa/C4_volante_8ms.png) · [C5 métricas frente a v](../matlab/figuras_comparativa/C5_metricas_vs_v.png).

**Error máximo [m]:**

| Controlador | 7 m/s | 8 m/s | 9 m/s | 10 m/s |
|---|---|---|---|---|
| Pure Pursuit | 0,604 | 0,623 | 0,634 | 0,607 |
| Stanley | 0,144 | 0,113 | 0,300 | 1,048 |
| LQR final | **0,015** | **0,027** | 0,371 | 1,087 |
| MPC (límites de volante) | 0,021 | 0,058 | 0,436 | 1,165 |
| MPC + agarre | — | 0,058 | — | **0,936** |

**A 8 m/s:**

| Controlador | e medio [m] | $d\delta/dt$ [rad/s] | t cálculo medio [ms] |
|---|---|---|---|
| Pure Pursuit | 0,100 | 0,7 | — |
| Stanley | 0,030 | 1,7 | — |
| LQR final | 0,003 | 2,1 | — |
| MPC + agarre | 0,004 | 0,7 | 5,0 |

![Los cuatro controladores en E3 a 8 m/s](figuras/fig_E3_8ms.png)

En la gráfica y en las tablas se ve cómo hasta 8 m/s el LQR gana de forma clara: 1,5 cm de error máximo a 7 m/s, 10 veces menos que Stanley y 40 veces menos que el PP. A 10 m/s, en cambio, el error máximo del LQR (1,09 m) supera al del PP, que mantiene un error prácticamente constante de unos 0,6 m. Aun así, el LQR sigue teniendo menos error medio (0,04 frente a 0,10 m).

A 9–10 m/s todos llegan al tope de agarre (1,43 g). Solo el MPC con agarre mejora algo a 10 m/s (0,94 m), pero sigue casi a 1 m, en definitiva ningún control lateral crea agarre.

El MPC tiene el mismo error medio que el LQR (0,4 frente a 0,3 cm), pero su error máximo es el doble (5,8 frente a 2,7 cm).

Aun así, el MPC es el controlador más completo, no es el que menos error tiene, pero sí es el que mueve el volante de forma más realista (0,7 frente a 2,1 rad/s a 8 m/s del LQR) y es el único que permite incluir los límites físicos del coche. Incluyendo la restricción de agarre es el único que mejora a 10 m/s (0,94 frente a 1,09 m del LQR). El precio a pagar es su coste de computación, 5 ms de media por llamada, dentro de su periodo de 50 ms (detalle en [04c](04c_mpc_por_niveles.md)).

## 2. Robustez del LQR

El LQR es el mejor en §1, pero allí todo es ideal, conoce el coche y su estado exactos. Aquí le hago tres preguntas para ver si sigue siendo bueno cuando algo falla.

> En esta sección el error se mide con `erroresSeguimiento`, por eso el LQR nominal sale con 0,005 / 0,027 m y no con 0,015 / 0,027 m como en §1.

### 2.1 ¿Importa mucho cómo elijo Q y R?

| Pesos | e máx 7 m/s [m] | e máx 8 m/s [m] |
|---|---|---|
| R × 0,01 (volante muy barato) | 0,004 | 0,027 |
| R × 1 (Bryson, el elegido) | 0,005 | 0,027 |
| R × 100 (volante muy caro) | 0,026 | 0,028 |

**Qué se ve:** cambiando R por 10 000, el error a 8 m/s casi no se mueve (entre 2,2 y 3,0 cm con todos los pesos probados). El LQR no depende de un ajuste fino. Solo con R muy grande empeora a 7 m/s, porque gira el volante con demasiada calma.

Recursos: [QR1](../matlab/figuras_QR/QR1_metricas.png) · [QR2](../matlab/figuras_QR/QR2_ey_8ms.png) · [QR3](../matlab/figuras_QR/QR3_delta_8ms.png) · [tabla completa](../matlab/figuras_QR/tabla_QR.md)

### 2.2 ¿Y si el coche real no es como mi modelo?

Error máximo a 8 m/s [m]:

| Coche | PP | Stanley | LQR |
|---|---|---|---|
| Nominal | 0,616 | 0,103 | **0,027** |
| Neumáticos $C_\alpha$ × 0,8 | 0,580 | 0,089 | **0,032** |
| Más pesado (m, $I_z$ × 1,2) | 0,588 | 0,091 | **0,034** |
| Menos agarre (μ × 0,8) | 0,604 | **0,244** | 0,346 |

**Qué se ve:** si me equivoco en el neumático o en la masa, el LQR sigue siendo el mejor con diferencia. Si hay menos agarre, a 8 m/s el coche ya no puede dar las curvas (el tope baja de 1,43 g a unos 1,14 g) y el LQR pasa a ser peor que Stanley. En ese caso la única solución para todos es bajar la velocidad.

Recursos: [RB1](../matlab/figuras_robustez/RB1_emax.png) · [RB2](../matlab/figuras_robustez/RB2_ey_8ms_LQR.png) · [tabla completa](../matlab/figuras_robustez/tabla_robustez.md)

### 2.3 ¿Y si no conozco el estado exacto?

Aquí el controlador recibe el estado estimado por el EKF, que se equivoca unos 0,3 m en la posición. A 8 m/s:

| Controlador | e máx [m] | Volante en el tope |
|---|---|---|
| PP | 0,724 | 0 % |
| Stanley | 0,554 | 4 % |
| LQR (R de Bryson) | 1,423 | **76 %** |

**Qué se ve:** el LQR pasa de ser el mejor a ser el peor. Sus ganancias son tan altas que persigue el ruido del EKF. Ejemplo: con $k_1 \approx 4{,}5$ rad/m, un error de estimación de solo 0,1 m ya pide 0,45 rad de volante, casi el tope (0,5 rad).

**Solución: subir R** para que el volante sea más tranquilo (E5 sin obstáculo, LQR final):

| R | e máx [m] | Volante en el tope |
|---|---|---|
| × 10 | 1,011 | 37,5 % |
| × 100 | 0,541 | 2,4 % |
| × 1000 | **0,505** | **0 %** |

Recursos: [SE1](../matlab/figuras_sensores/SE1_ey_8ms.png) · [SE2](../matlab/figuras_sensores/SE2_delta_8ms.png) · [tabla completa](../matlab/figuras_sensores/tabla_sensores.md) · `matlab/figuras_sensores/salida_sensoresLQR_pesos.txt`

### 2.4 Decisión

- **E3 (estado perfecto):** R de Bryson. El volante puede ser rápido porque la medida es buena.
- **E5 (estado estimado):** R × 1000. Mejor un volante tranquilo que uno que persigue el ruido.

## 3. E5: sensores, EKF y obstáculo

**Recursos:** `pruebaE5_LQR.m` · salida en `matlab/figuras_E5/salida_pruebaE5_LQR.txt`.

| Controlador (8 m/s) | e máx [m] | δ sat. | rms dδ/dt [rad/s] | Parada antes del obstáculo |
|---|---|---|---|---|
| PP | 0,248 | 0 % | 5,0 | 14,8 m |
| Stanley | 0,268 | 8,3 % | 11,7 | 14,8 m |
| LQR, R normal | 0,367 | 70 % | 20,7 | 14,8 m |
| LQR, R × 1000 | 0,163 | 0 % | 2,8 | 14,9 m |
| MPC | 0,580 | — | — | 13,0 m |

La fila del MPC sale del live script con las mismas condiciones (8 m/s sin perfil, obstáculo al 14 % de la vuelta).

En el live script dejo el obstáculo al 90 % de la vuelta para ver mejor el comportamiento del EKF con y sin perfil de velocidad. Ahí el MPC da 0,80 m de error máximo y para a 15,1 m.

Con el estado estimado, el LQR con R normal tiene el volante en el tope el 70 % del tiempo y es el peor de los cuatro primeros (PP, Stanley y los dos LQR). Subiendo R × 1000 deja de saturar y pasa a ser el mejor (0,16 m de error máximo) con el volante más suave (2,8 rad/s). Es la misma conclusión que en §2.3, ahora en la prueba completa.

El frenado de emergencia funciona con todos: con PP, Stanley y LQR el coche para a unos 15 m del obstáculo y con el MPC a 13 m. Es lógico que sean parecidos, porque el AEB depende del EKF y del freno, no del control lateral. 

El MPC también funciona en E5 (`p.elegir_modelo = 4`) y con él se hacen las tres vueltas de E5, sigue la pista y frena a tiempo. Pero aquí su error máximo (0,58 m) es más del triple que el del LQR con R × 1000 (0,16 m) y también peor que PP y Stanley. Hipótesis, sin comprobar: le pasa lo mismo que al LQR con R normal, persigue el ruido del EKF, porque sus pesos están ajustados para E3 con el estado perfecto.

## 4. Perfil de velocidad

Detalle en [04d](04d_perfil_velocidad.md).

| Caso (E3) | t vuelta [s] | e máx [m] |
|---|---|---|
| Velocidad fija 7 m/s | 30,2 | 0,02 |
| Velocidad fija 8 m/s | 26,5 | 0,06 |
| **Perfil de velocidad** | **12,5** | **0,02** |

Con el mismo control lateral, la vuelta baja de 30,2 a 12,5 s y el error máximo sigue en 2 cm. En §1 todos los controladores tardaban lo mismo en dar la vuelta porque la velocidad era fija. Con el perfil, el tiempo depende de la pista y de los límites del coche, no de la consigna.

**Tres vueltas en E5 con el MPC:** Con esto simplemente quería probar el comportamiento a medida que se iba dibujando la trazada y si esta era capaz de mejorarse con cada vuelta. Para ello, en la vuelta 1 va despacio (v fija) y guarda su posición estimada con GPS + EKF. Esa trayectoria se filtra y se utiliza como trazada para las vueltas 2 y 3. 

Resultados:

| Vuelta | t vuelta [s] | e máx [m] |
|---|---|---|
| 1 (explorar) | 34,6 | 0,60 |
| 2 | 20,1 | 1,02 |
| 3 | 16,3 | 1,10 |
| Referencia: pista conocida desde el principio, mismos ajustes que la vuelta 3 | 16,1 | 0,83 |

La vuelta 3 tarda solo 0,2 s más que si conociera la pista desde el principio. El error sube porque va más rápido y con el estado estimado, pero el coche completa las tres vueltas. Frente a la referencia, aprender la pista cuesta 0,2 s y 27 cm más de error máximo (1,10 frente a 0,83 m).

## 5. Conclusiones

**Qué aporta cada controlador:**

| Controlador | Lo mejor | Lo peor | Dónde lo usaría |
|---|---|---|---|
| PP | Simple y muy tolerante al ruido (0 % de saturación con EKF) | Recorta siempre las curvas: unos 0,6 m de error | Primera vuelta, para explorar |
| Stanley | Unas 3 veces menos error medio que el PP hasta 9 m/s (pico entre 2 y 5 veces menor) | Volante nervioso y se descontrola a 10 m/s (1,05 m) | Pistas lentas, como apoyo |
| LQR final | El que menos error tiene hasta 8 m/s (1,5 cm a 7 m/s) | Persigue el ruido del EKF si R no se sube | E3 y, con R × 1000, E5 |
| MPC + agarre | Volante suave y respeta los límites del coche | 5 ms de cálculo; error máximo doble que el LQR en E3 y triple en E5 | Cerca del límite de agarre, con buen estado |

**Resultados:**
- El LQR es el que menos error tiene hasta 8 m/s: 1,5 cm a 7 m/s, 10 veces menos que Stanley.
- A 9–10 m/s todos llegan al tope de agarre (1,43 g). Ningún control lateral lo evita, solo el MPC con agarre mejora algo.
- Con el estado estimado, el LQR solo funciona subiendo R × 1000. Entonces es el mejor también en E5.
- El perfil de velocidad baja la vuelta de E3 (30,2 a 12,5 s) sin empeorar el error.

**Opiniones de diseño:**
- En este circuito el LQR es suficiente para seguir la línea. El MPC compensa cuando se trabaja cerca del límite de agarre, que es donde más se puede ganar.
- La mayor mejora no vino del control lateral, sino de la velocidad. Pasar de 7 m/s fijos a un perfil ahorra 17,7 s por vuelta. Cambiar de controlador, a la misma velocidad, no cambia el tiempo.
- **Por qué el MPC en la versión de competición.** Con el perfil de velocidad el tiempo de vuelta no depende del controlador lateral, así que elijo por cómo conduce. El MPC mueve el volante tres veces más suave que el LQR (0,7 frente a 2,1 rad/s a 8 m/s), se anticipa a la curva que viene y respeta el tope y la velocidad de giro del volante dentro del QP, que es lo que pediría una dirección real. El precio es más error máximo: 2,2 cm con el perfil en E3 (lejos de los conos), pero en E5 el MPC llega a 0,58 m frente a los 0,16 m del LQR con R × 1000 (mismas condiciones, §3) y a 0,80 m con el perfil, cerca de los 0,9 m en los que tocaría conos. Es un compromiso, no el controlador con menos error.

**Límites del trabajo:**
- Todo es simulación, con un modelo de neumático simple.
- Solo se ha usado una pista de autocross.
- El MPC no se ha probado ajustando sus pesos para mejorar E5, ni con las pruebas de robustez de §2.

**Posibles siguientes pasos y mejoras:** que el MPC decida a la vez el volante y la velocidad ($F_x$), en lugar de usar un perfil calculado antes. También queda ajustar los pesos del MPC para E5, igual que se subió R × 1000 en el LQR.
