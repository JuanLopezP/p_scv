# 05b. Control lateral LQR, nivel a nivel

> Fuente principal para redactar: `lqr/memoria/PROCEDIMIENTO_LQR.md`. Tabla de todos los niveles: [`figuras/tabla_niveles.md`](figuras/tabla_niveles.md).

> El modelo interno (bicicleta en errores) está en [`05_modelo_propuesto.md`](05_modelo_propuesto.md) §1. La comparativa y el cierre del LQR, en [`06`](06_validacion_resultados.md) §1–2.

## 1. Nivel 0: LQR mínimo
- **Qué quería probar:** ✍️
- **Qué hice:** `controlLateralLQR_N0.m`
- **Figura:** `figuras/N0_7ms.png` (y tu captura `figuras/N0_delta_7ms.png`)
- **Pruebas y ajustes:** ✍️ variantes de comparación `controlLateralLQRsimple.m` / `LQRmedio.m` (K fija, Euler, sin ff).
- **Qué aprendí:** ✍️ Error pequeño pero dδ/dt ≈ 160 rad/s. ¿Por qué?

## 2. Nivel 1: errores sobre la pista interpolada
- **Qué quería probar:** ✍️
- **Qué hice:** `controlLateralLQR_N1.m`
- **Figura:** `figuras/N1_7ms.png` · `figuras/zoom_delta_N0_N1_N2.png`
- **Pruebas y ajustes:** ✍️ ¿por qué saltaba δ con los errores por segmentos? Diagnóstico con `figuras/zoom_delta_N0_N1_N2.png`.
- **Qué aprendí:** ✍️ dδ/dt baja de ~160 a ~4 rad/s.

## 3. Nivel 2: prealimentación por curvatura
- **Qué quería probar:** ✍️
- **Qué hice:** `controlLateralLQR_N2.m` (δ = −K·x + δ_ff)
- **Figura:** `figuras/N2_7ms.png`
- **Pruebas y ajustes:** ✍️ con y sin δ_ff a la misma v; qué pasa a 9–10 m/s (saturación).
- **Qué aprendí:** ✍️ e máx 0,056 → 0,015 m a 7 m/s. Qué término de δ_ff elimina el error en curva.

## 4. Nivel 3: Riccati a mano
- **Qué quería probar:** ✍️
- **Qué hice:** `riccatiNivel3.m`, comparado con `dlqr`
- **Figura:** `figuras/N3_convergencia_riccati.png` · `figuras/N3_convergencia_riccati_matlab.png`
- **Pruebas y ajustes:** ✍️ lo que falló hasta converger; tolerancia e iteraciones; comparación numérica de K con `dlqr`.
- **Qué aprendí:** ✍️ Mismos resultados que N2 (es la prueba de que está bien). Cuenta lo que te costó la convergencia.

## 5. Nivel 4: gain scheduling
- **Qué quería probar:** ✍️
- **Qué hice:** `gananciasNivel4.m`, `controlLateralLQR_N4.m`
- **Figura:** `figuras/N4_gain_scheduling.png` · `figuras/N4_7ms.png`
- **Pruebas y ajustes:** ✍️ tabla de K frente a v (`tablaGananciasLQR.m`); interpolación elegida.
- **Qué aprendí:** ✍️ En E3 (v casi constante) no cambia nada. ¿Cuándo sí importaría?

## 6. Fallos y cómo los diagnostiqué
| Fecha | Qué pasó | Causa | Lección |
|---|---|---|---|
| 23-11 | e máx = 0,6231 m, idéntico a PP a 8 m/s | La sección E5 del livescript pisaba `p.elegir_modelo` y `p.v_set` | ✍️ |
| ✍️ | | | |

> ✍️ Añade cualquier otro tropiezo (Riccati, signos, unidades). Fuente: `PROCEDIMIENTO_LQR.md` §10. Al profesor le interesa ver cómo razonas cuando algo falla.
