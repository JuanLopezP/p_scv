# 3. Control lateral LQR, nivel a nivel

> Fuente principal para redactar: `lqr/memoria/PROCEDIMIENTO_LQR.md`. Tabla de todos los niveles: [`figuras/tabla_niveles.md`](figuras/tabla_niveles.md).

## 3.1 Modelo interno: bicicleta en errores
> ✍️ Estado `[e_y, ė_y, e_ψ, ė_ψ]`, hipótesis (v constante, ángulos pequeños, neumático lineal) y discretización. Fuente: `PROCEDIMIENTO_LQR.md` §3, `apuntes_control_lateral/seccion3_bicicleta_errores.md`.

**Validación:** `figuras/validacion_modelo.png`
> ✍️ Dónde acierta y dónde falla (≈ 35 % en la horquilla, neumático saturado).

## 3.2 Nivel 0: LQR mínimo
- **Qué quería probar:** ✍️
- **Qué hice:** `controlLateralLQR_N0.m`
- **Figura:** `figuras/N0_7ms.png` (y tu captura `figuras/N0_delta_7ms.png`)
- **Pruebas y ajustes:** ✍️ variantes de comparación `controlLateralLQRsimple.m` / `LQRmedio.m` (K fija, Euler, sin ff).
- **Qué aprendí:** ✍️ Error pequeño pero dδ/dt ≈ 160 rad/s. ¿Por qué?

## 3.3 Nivel 1: errores sobre la pista interpolada
- **Qué quería probar:** ✍️
- **Qué hice:** `controlLateralLQR_N1.m`
- **Figura:** `figuras/N1_7ms.png` · `figuras/zoom_delta_N0_N1_N2.png`
- **Pruebas y ajustes:** ✍️ ¿por qué saltaba δ con los errores por segmentos? Diagnóstico con `figuras/zoom_delta_N0_N1_N2.png`.
- **Qué aprendí:** ✍️ dδ/dt baja de ~160 a ~4 rad/s.

## 3.4 Nivel 2: prealimentación por curvatura
- **Qué quería probar:** ✍️
- **Qué hice:** `controlLateralLQR_N2.m` (δ = −K·x + δ_ff)
- **Figura:** `figuras/N2_7ms.png`
- **Pruebas y ajustes:** ✍️ con y sin δ_ff a la misma v; qué pasa a 9–10 m/s (saturación).
- **Qué aprendí:** ✍️ e máx 0,056 → 0,015 m a 7 m/s. Qué término de δ_ff elimina el error en curva.

## 3.5 Nivel 3: Riccati a mano
- **Qué quería probar:** ✍️
- **Qué hice:** `riccatiNivel3.m`, comparado con `dlqr`
- **Figura:** `figuras/N3_convergencia_riccati.png` · `figuras/N3_convergencia_riccati_matlab.png`
- **Pruebas y ajustes:** ✍️ lo que falló hasta converger; tolerancia e iteraciones; comparación numérica de K con `dlqr`.
- **Qué aprendí:** ✍️ Mismos resultados que N2 (es la prueba de que está bien). Cuenta lo que te costó la convergencia.

## 3.6 Nivel 4: gain scheduling
- **Qué quería probar:** ✍️
- **Qué hice:** `gananciasNivel4.m`, `controlLateralLQR_N4.m`
- **Figura:** `figuras/N4_gain_scheduling.png` · `figuras/N4_7ms.png`
- **Pruebas y ajustes:** ✍️ tabla de K frente a v (`tablaGananciasLQR.m`); interpolación elegida.
- **Qué aprendí:** ✍️ En E3 (v casi constante) no cambia nada. ¿Cuándo sí importaría?

## 3.7 Comparativa PP / Stanley / LQR final
Figuras: [C1](../../matlab/figuras_comparativa/C1_trayectoria_8ms.png) · [C2](../../matlab/figuras_comparativa/C2_error_7ms.png) · [C3](../../matlab/figuras_comparativa/C3_error_8ms.png) · [C4](../../matlab/figuras_comparativa/C4_volante_8ms.png) · [C5](../../matlab/figuras_comparativa/C5_metricas_vs_v.png) · [tabla](../../matlab/figuras_comparativa/tabla_comparativa.md)
> ✍️ 4–5 líneas. Resultado: LQR gana a 7–8 m/s. A 9–10 m/s ninguno, porque falta agarre.

## 3.8 Fallos y cómo los diagnostiqué
| Fecha | Qué pasó | Causa | Lección |
|---|---|---|---|
| 23-11 | e máx = 0,6231 m, idéntico a PP a 8 m/s | La sección E5 del livescript pisaba `p.elegir_modelo` y `p.v_set` | ✍️ |
| ✍️ | | | |

> ✍️ Añade cualquier otro tropiezo (Riccati, signos, unidades). Fuente: `PROCEDIMIENTO_LQR.md` §10. Al profesor le interesa ver cómo razonas cuando algo falla.

## 3.9 Cierre del LQR
| Ensayo | Figuras | Tabla | Pregunta que responde |
|---|---|---|---|
| Sensibilidad Q/R | [QR1](../../matlab/figuras_QR/QR1_metricas.png) · [QR2](../../matlab/figuras_QR/QR2_ey_8ms.png) · [QR3](../../matlab/figuras_QR/QR3_delta_8ms.png) | [tabla_QR](../../matlab/figuras_QR/tabla_QR.md) | ✍️ |
| Robustez del modelo | [RB1](../../matlab/figuras_robustez/RB1_emax.png) · [RB2](../../matlab/figuras_robustez/RB2_ey_8ms_LQR.png) | [tabla_robustez](../../matlab/figuras_robustez/tabla_robustez.md) | ✍️ |
| Sensores + EKF | [SE1](../../matlab/figuras_sensores/SE1_ey_8ms.png) · [SE2](../../matlab/figuras_sensores/SE2_delta_8ms.png) | [tabla_sensores](../../matlab/figuras_sensores/tabla_sensores.md) | ✍️ |

> ✍️ Una frase por fila con el dato clave (p. ej. con EKF el LQR de Bryson satura el 75 % del tiempo: persigue el ruido del estimador) + la decisión del 30-11 (Bryson en E3, R × 1000 con EKF en E5). Fuente: `PROCEDIMIENTO_LQR.md` §8 ter–quinquies.
