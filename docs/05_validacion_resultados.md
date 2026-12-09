# 05. Validación y resultados (VISTA PREVIA)

> **Borrador de estructura.** Mantiene las secciones del `docs/05_validacion_resultados.md` actual y añade, en cada una, qué recurso usar y los números que ya tengo. Los ✍️ son para mi texto. El inventario completo de figuras, tablas y scripts está en [`inventario_recursos_06.md`](inventario_recursos_06.md).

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
| $d\delta/dt$ | Velocidad del volante (entre pasos de 2 ms o en ventanas de 50 ms) | rad/s |
| δ sat. | % del tiempo con el volante en el tope | % |
| t cálculo | Tiempo que tarda el controlador en cada llamada | ms |

Lista completa, con el nombre de cada variable en el código: [nomenclatura](nomenclatura.md).
</details>

> Aquí comparo los métodos entre sí y pongo a prueba el LQR final. El detalle de cada nivel está en `04a`–`04c`.

## 0. Cómo mido (antes de los resultados)

> ✍️ 3–4 líneas. Es lo que hace que todas las tablas se puedan comparar.

- Prueba: E3 autocross, vuelta completa, a 7, 8, 9 y 10 m/s. Quito los 2 primeros segundos (arranque).
- Error: uso el "error real" (`erroresSeguimiento`, pista interpolada) y no el de `errorLateral`, que da saltos al cambiar de tramo. Ejemplo: PP a 7 m/s da 0,604 m con `errorLateral` y 0,595 m con el real.
- Volante: mido $d\delta/dt$ en ventanas de 50 ms. Entre pasos de 2 ms el MPC parece brusco porque cambia δ a saltos cada 50 ms (0,15 rad en 2 ms ya son 75 rad/s).
- ⚠️ Revisar: la tabla del MPC (`LEEME_MPC.md` §3) usa `errorLateral` y se hizo en Octave. Hay que repetirla en MATLAB con el error real antes de usarla aquí (ver inventario, pendiente 1).

## 1. Comparativa PP / Stanley / LQR final

**Recursos:** [C1 trayectoria 8 m/s](../matlab/figuras_comparativa/C1_trayectoria_8ms.png) · [C2 error 7 m/s](../matlab/figuras_comparativa/C2_error_7ms.png) · [C3 error 8 m/s](../matlab/figuras_comparativa/C3_error_8ms.png) · [C4 volante 8 m/s](../matlab/figuras_comparativa/C4_volante_8ms.png) · [C5 métricas frente a v](../matlab/figuras_comparativa/C5_metricas_vs_v.png) · [tabla](../matlab/figuras_comparativa/tabla_comparativa.md). Script: `comparativaE3.m`.

| v [m/s] | e máx PP [m] | e máx Stanley [m] | e máx LQR [m] | a_y máx LQR [g] |
|---|---|---|---|---|
| 7 | 0,595 | 0,134 | 0,005 | 1,08 |
| 8 | 0,616 | 0,103 | 0,027 | 1,41 |
| 9 | 0,626 | 0,300 | 0,371 | 1,43 |
| 10 | 0,597 | 1,048 | 1,087 | 1,43 |

**Ideas para el texto (✍️ 4–5 líneas):**
- Hasta 8 m/s el LQR gana claro. A 7 m/s su error es 27 veces menor que el de Stanley (5 mm frente a 13 cm).
- A 9–10 m/s los tres llegan a 1,43 g, que es el tope de agarre. Ningún control lateral crea agarre.
- PP tiene un error casi constante (unos 0,6 m) porque siempre recorta las curvas igual.
- Ojo con el volante de Stanley: 33 rad/s entre pasos de 2 ms, pero solo 1–2 rad/s en ventanas de 50 ms. Es vibración, no giro sostenido.

## 2. Cierre del LQR

| Ensayo | Recursos | Pregunta | Dato clave |
|---|---|---|---|
| Sensibilidad Q/R | [QR1](../matlab/figuras_QR/QR1_metricas.png) · [QR2](../matlab/figuras_QR/QR2_ey_8ms.png) · [QR3](../matlab/figuras_QR/QR3_delta_8ms.png) · [tabla](../matlab/figuras_QR/tabla_QR.md) | ¿Importa mucho cómo elijo Q y R? | A 8 m/s el e máx queda entre 2,2 y 3,0 cm con cualquier peso. R × 100 sí empeora 7 m/s (5 → 26 mm) |
| Robustez del modelo | [RB1](../matlab/figuras_robustez/RB1_emax.png) · [RB2](../matlab/figuras_robustez/RB2_ey_8ms_LQR.png) · [tabla](../matlab/figuras_robustez/tabla_robustez.md) | ¿Y si el coche real no es como mi modelo? | Con ±20 % en $C_\alpha$, m o $I_z$ el error del LQR como mucho se duplica. Con μ × 0,8 a 8 m/s sube a 0,35 m y queda peor que Stanley (0,24 m) |
| Sensores + EKF | [SE1](../matlab/figuras_sensores/SE1_ey_8ms.png) · [SE2](../matlab/figuras_sensores/SE2_delta_8ms.png) · [tabla](../matlab/figuras_sensores/tabla_sensores.md) | ¿Y si no conozco el estado exacto? | Con el estado estimado, el LQR de Bryson satura el 75 % del tiempo a 8 m/s. Persigue el ruido del EKF (0,3 m de error de posición) |

> ✍️ Una frase por fila. Cerrar con la decisión del 30-11: R de Bryson en E3 (estado perfecto) y R × 1000 en E5 (estado estimado). Fuente de números: `PROCEDIMIENTO_LQR.md` §8 ter–quinquies.

> ⚠️ La tabla `tabla_sensores.md` no tiene las filas R × 100 y R × 1000. Esos números solo están en `PROCEDIMIENTO_LQR.md` §8 quinquies (salen por consola de `sensoresLQR_pesos.m`). Ver pendiente 3.

**Ejemplo para explicar el tercer ensayo (simple):** con $k_1 \approx 4{,}5$ rad/m, un error de estimación de 0,1 m ya pide 0,45 rad de volante, casi el tope (0,5 rad).

## 3. Comparativa final en E3 (con el MPC)

**Recursos:** `LEEME_MPC.md` §3 (tabla completa, Octave, 25-11) · [fig_E3_8ms](figuras/fig_E3_8ms.png) (Octave). Script en MATLAB: `pruebaMPC_E3.m` (con `con_agarre = true` añade "MPC + agarre").

| Método | e máx 8 m/s [m] | e máx 10 m/s [m] | dδ/dt 50 ms a 8 m/s [rad/s] | t cálculo medio [ms] |
|---|---|---|---|---|
| PP | 0,623 | 0,607 | 0,7 | — |
| Stanley | 0,113 | 1,048 | 1,7 | — |
| LQR con ff | 0,027 | 1,087 | 2,1 | — |
| MPC + agarre | 0,058 | 0,936 | 0,7 | 3,2 |

> ⚠️ Números provisionales: son de Octave y con `errorLateral`. Sustituir por la tabla de MATLAB cuando la repita (pendiente 1).

**Ideas para el texto (✍️ 4–5 líneas):**
- A 8 m/s el MPC iguala al LQR en error medio (3–4 mm) pero su pico es el doble (5,8 frente a 2,7 cm). Actúa cada 50 ms y no cada 2 ms.
- Las restricciones de volante no llegan a activarse en este circuito. "Con" y "sin" restricciones dan lo mismo.
- A 10 m/s el MPC con agarre es el único que mejora algo (0,94 m frente a 1,09 del LQR) y deja de saturar el volante. Pero sigue casi a 1 m de la línea.
- Tiempo de cálculo: 3 ms de media frente a 50 ms disponibles. Cabe en tiempo real (falta medirlo en MATLAB con `quadprog`).

## 4. Integración en E5 (sensores, EKF, obstáculo)

**Recursos:** `pruebaE5_LQR.m` (solo saca texto por consola, sin figura ni tabla guardada). Números en `PROCEDIMIENTO_LQR.md` §8 quinquies.

| Controlador (8 m/s) | e máx [m] | δ sat. | rms dδ/dt [rad/s] | Parada antes del obstáculo |
|---|---|---|---|---|
| PP | 0,182 | 0 % | 4,5 | 15,4 m |
| Stanley | 0,351 | 18 % | 12,5 | 15,2 m |
| LQR, R normal | 1,045 | 90 % | 15,9 | 15,0 m |
| LQR, R × 1000 | 0,162 | 0 % | 3,8 | 15,5 m |

> ✍️ 3–4 líneas. Con R × 1000 el LQR deja de saturar y es el mejor en E5. El frenado de emergencia funciona igual con los cuatro. Falta una figura (pendiente 4). ¿Y el MPC en E5? No está probado: decidir si se prueba o se dice como límite.

## 5. Conclusiones

> ✍️ Igual que en el 04b: tabla corta "qué aporta cada controlador" y luego resultados, opiniones y límites por separado.

| Controlador | Lo mejor | Lo peor | Dónde lo usaría |
|---|---|---|---|
| PP | ✍️ | ✍️ | ✍️ |
| Stanley | ✍️ | ✍️ | ✍️ |
| LQR final | ✍️ | ✍️ | ✍️ |
| MPC + agarre | ✍️ | ✍️ | ✍️ |

- **Resultados:** ✍️ 3 puntos con número (p. ej. 5 mm a 7 m/s, límite en 1,43 g, R × 1000 con EKF).
- **Opiniones de diseño:** ✍️ ¿compensa el MPC frente al LQR en este circuito? (mi lectura: no a velocidades con agarre).
- **Límites del trabajo:** ✍️ solo simulación, neumático simple, parte en Octave y parte en MATLAB, una sola pista.
- **Siguiente paso:** ✍️ el problema ya no es el volante sino la velocidad: perfil de velocidad que frene antes de la horquilla.
