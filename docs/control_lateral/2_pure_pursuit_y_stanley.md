# 2. Línea base: Pure Pursuit y Stanley

> Gran parte ya está en `06_resultados.md` §1–5. Aquí resumes y enlazas; no lo copies entero.

## 2.1 Montaje común de las pruebas
Ver tabla de `06_resultados.md` §1 (planta, `simularE3`, pista, `dt`, métricas). Interfaz: `[delta, mem] = f(est, path, p, mem)` con selector `controlLateral.m`.

## 2.2 Pure Pursuit
- **Qué quería probar:** ✍️
- **Qué hice:** `controlLateralPP.m` (ley de la P4, punto de referencia en el CG).
- **Figura:** `figuras/PP_ey_8ms.png`
- **Pruebas y ajustes:** ✍️ barrido de v 5–11 m/s (codo a 8–9 m/s); efecto de `Ld0` y `kLd` si los tocaste.
- **Qué aprendí:** ✍️ Error ≈ 0,6 m en todas las v. Explica por qué: no ve la deriva ni la curvatura.

> ✍️ Incidencia (1–2 líneas): el resultado a 8 m/s salió por error de sección del livescript (E5 pisaba `p`). Fuente: `PROCEDIMIENTO_LQR.md` §10.

## 2.3 Stanley
- **Qué quería probar:** ✍️
- **Qué hice:** `controlLateralStanley.m` (Thrun et al. 2006, §9.2, ec. 7).
- **Figura:** `figuras/pp_vs_stanley.png`
- **Pruebas y ajustes:** ✍️ ajuste de k y k_s (`06` §4); diagnóstico del pico a 10 m/s (`06` §5.1).
- **Qué aprendí:** ✍️ Mejor a 7–8 m/s; pico de 1,05 m a 10 m/s.

> ⚠️ Corrige la conclusión de `06` §3: los 33 rad/s de dδ/dt son vibración, no giro sostenido (1–2 rad/s en ventana de 50 ms). Fuente: `LEEME_MPC.md` §3.

## 2.4 Qué deja pendiente la línea geométrica
> ✍️ 3 líneas: sin modelo dinámico ni anticipación de la curva → motiva el LQR. Fuente: `comparativa_escalera.md` §2.
