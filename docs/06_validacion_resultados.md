# 06. Validación y resultados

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
| e medio / e máx | Media y máximo de $\lvert e_y \rvert$ en la vuelta (sin los 2 primeros s) | m |
| $d\delta/dt$ | Velocidad del volante (entre pasos de 2 ms o en ventanas de 50 ms) | rad/s |
| δ sat. | % del tiempo con el volante en el tope | % |
| t cálculo | Tiempo que tarda el controlador en cada llamada | ms |

Lista completa, con el nombre de cada variable en el código: [nomenclatura](nomenclatura.md).
</details>

> Comparativa entre métodos, ensayos de cierre (sensibilidad, robustez, sensores), E5 y conclusiones. El detalle de cada nivel está en `05a`–`05c`.

## 1. Comparativa PP / Stanley / LQR final
Figuras: [C1](../matlab/figuras_comparativa/C1_trayectoria_8ms.png) · [C2](../matlab/figuras_comparativa/C2_error_7ms.png) · [C3](../matlab/figuras_comparativa/C3_error_8ms.png) · [C4](../matlab/figuras_comparativa/C4_volante_8ms.png) · [C5](../matlab/figuras_comparativa/C5_metricas_vs_v.png) · [tabla](../matlab/figuras_comparativa/tabla_comparativa.md)
> ✍️ 4–5 líneas. Resultado: LQR gana a 7–8 m/s. A 9–10 m/s ninguno, porque falta agarre.

## 2. Cierre del LQR
| Ensayo | Figuras | Tabla | Pregunta que responde |
|---|---|---|---|
| Sensibilidad Q/R | [QR1](../matlab/figuras_QR/QR1_metricas.png) · [QR2](../matlab/figuras_QR/QR2_ey_8ms.png) · [QR3](../matlab/figuras_QR/QR3_delta_8ms.png) | [tabla_QR](../matlab/figuras_QR/tabla_QR.md) | ✍️ |
| Robustez del modelo | [RB1](../matlab/figuras_robustez/RB1_emax.png) · [RB2](../matlab/figuras_robustez/RB2_ey_8ms_LQR.png) | [tabla_robustez](../matlab/figuras_robustez/tabla_robustez.md) | ✍️ |
| Sensores + EKF | [SE1](../matlab/figuras_sensores/SE1_ey_8ms.png) · [SE2](../matlab/figuras_sensores/SE2_delta_8ms.png) | [tabla_sensores](../matlab/figuras_sensores/tabla_sensores.md) | ✍️ |

> ✍️ Una frase por fila con el dato clave (p. ej. con EKF el LQR de Bryson satura el 75 % del tiempo: persigue el ruido del estimador) + la decisión del 30-11 (Bryson en E3, R × 1000 con EKF en E5). Fuente: `PROCEDIMIENTO_LQR.md` §8 ter–quinquies.

## 3. Comparativa final en E3
Tabla completa: `LEEME_MPC.md` §3. Pon aquí solo una fila por método a 8 y a 10 m/s.

| Método | e máx 8 m/s | e máx 10 m/s | dδ/dt (50 ms) | t cálculo |
|---|---|---|---|---|
| PP | | | | — |
| Stanley | | | | — |
| LQR con ff | | | | — |
| MPC + agarre | | | | |

> ✍️ Mide el volante en ventanas de 50 ms para comparar con justicia (explica por qué en una línea).

## 4. Integración en E5 (sensores, EKF, obstáculo)
> ✍️ 3–4 líneas con el resultado de `pruebaE5_LQR.m`. Fuente: `PROCEDIMIENTO_LQR.md` §8 quinquies. Figura ⏳ pendiente.

## 5. Conclusiones
- **Resultados:** ✍️ (3 puntos con número)
- **Opiniones de diseño:** ✍️ (¿compensa el MPC frente al LQR en este circuito?)
- **Límites del trabajo:** ✍️ (simulación, neumático simple, Octave vs MATLAB)
- **Siguiente paso:** ✍️ (MPC que coordine F_x y δ; Tema 3.3, diap. 16–17)
