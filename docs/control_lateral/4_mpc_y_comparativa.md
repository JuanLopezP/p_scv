# 4. MPC por niveles y comparativa final

> Fuente principal: `mpc/LEEME_MPC.md` (§2 niveles, §3 resultados) y `apuntes_control_lateral/seccion5_mpc.md`.

## 4.1 Qué añade el MPC al LQR
> ✍️ 3–4 líneas: horizonte, previsión de curvatura, restricciones explícitas. Mismo modelo interno que el LQR (cap. 3.1).

## 4.2 Nivel 1: previsión de la curva
- **Qué quería probar:** ✍️
- **Qué hice:** `previewCurvatura.m`, `pruebaNivel1_preview.m`
- **Figura:** `figuras/fig_nivel1_preview.png` · `figuras/fig_pista_y_curvatura.png`
- **Pruebas y ajustes:** ✍️ sin previsión (κ constante): e máx 0,058 → 0,067 m.
- **Qué aprendí:** ✍️

## 4.3 Nivel 2: predicción en una fórmula
- **Qué quería probar:** ✍️
- **Qué hice:** `matricesPrediccion.m` (X = Φ·x₀ + Γ·U + …), `pruebaNivel2_prediccion.m`
- **Figura:** ⏳ pendiente, genérala con `pruebaNivel2_prediccion.m`
- **Pruebas y ajustes:** ✍️ comprobaste la predicción contra simulación paso a paso (si lo hiciste).
- **Qué aprendí:** ✍️

## 4.4 Nivel 3: MPC sin restricciones frente a LQR
- **Qué quería probar:** ✍️
- **Qué hice:** `equilibrioCurva.m`, `construirQP_MPC.m`, `pruebaNivel3_MPCvsLQR.m`
- **Figura:** `figuras/fig_E3_8ms.png`
- **Pruebas y ajustes:** ✍️ T_s = 0,02 s y N = 25: 0,045 m; S = 0: mismo error, volante al doble de rápido.
- **Qué aprendí:** ✍️ Igual error medio; pico 0,058 vs 0,027 m a 8 m/s. Explica por qué (modelo lineal en la horquilla, T_s = 50 ms).

## 4.5 Nivel 4: restricciones de volante y de agarre
- **Qué quería probar:** ✍️
- **Qué hice:** `resolverQP.m`, `pruebaNivel4_restricciones.m` (+ agarre como restricción blanda)
- **Figura:** ⏳ pendiente (e máx frente a v: LQR / MPC / MPC + agarre)
- **Pruebas y ajustes:** ✍️ Δδ_max = 1 rad/s a 9 m/s: mismo error, 0 % saturación; tiempo de cálculo con y sin restricciones.
- **Qué aprendí:** ✍️ Las de volante no se activan; la de agarre quita la saturación a 9–10 m/s, pero el error sigue cerca de 1 m.

## 4.6 Comparativa final en E3
Tabla completa: `LEEME_MPC.md` §3. Pon aquí solo una fila por método a 8 y a 10 m/s.

| Método | e máx 8 m/s | e máx 10 m/s | dδ/dt (50 ms) | t cálculo |
|---|---|---|---|---|
| PP | | | | — |
| Stanley | | | | — |
| LQR con ff | | | | — |
| MPC + agarre | | | | |

> ✍️ Mide el volante en ventanas de 50 ms para comparar con justicia (explica por qué en una línea).

## 4.7 Integración en E5 (sensores, EKF, obstáculo)
> ✍️ 3–4 líneas con el resultado de `pruebaE5_LQR.m`. Fuente: `PROCEDIMIENTO_LQR.md` §8 quinquies. Figura ⏳ pendiente.

## 4.8 Conclusiones
- **Resultados:** ✍️ (3 puntos con número)
- **Opiniones de diseño:** ✍️ (¿compensa el MPC frente al LQR en este circuito?)
- **Límites del trabajo:** ✍️ (simulación, neumático simple, Octave vs MATLAB)
- **Siguiente paso:** ✍️ (MPC que coordine F_x y δ; Tema 3.3, diap. 16–17)
