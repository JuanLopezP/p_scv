# 05c. MPC por niveles

<details>
<summary>Leyenda de símbolos de este documento (clic para abrir)</summary>

| Símbolo | Qué es | Unidad |
|---|---|---|
| $x$ | Estado del modelo interno: $[e_y,\ \dot e_y,\ e_\psi,\ \dot e_\psi]$ | – |
| $e_y$ | Error lateral: distancia del CG al centro de la pista (> 0 a la izquierda). *Dónde estoy* | m |
| $e_\psi$ | Error de orientación $\psi - \psi_{ref}$. *Hacia dónde voy* respecto a la pista | rad |
| $\kappa$ | Curvatura de la pista, $1/R$ (0 en recta) | 1/m |
| $\delta$ | Ángulo de la dirección (> 0 gira a la izquierda) | rad |
| $Q$ | Peso de cada error en el coste (más grande = se corrige más) | – |
| $R$ | Peso del volante en el coste (más grande = volante más suave) | – |
| $S$ | Peso de los cambios de volante $\Delta\delta$ (suavidad) | – |
| $T_s$ | Periodo del MPC: cada cuánto recalcula (`p.mpc.Ts` = 0,05) | s |
| $N$ | Horizonte del MPC en pasos; $N T_s$ = segundos que mira al futuro | – |
| $\Delta\delta_{max}$ | Máxima velocidad de la dirección permitida al MPC (`p.mpc.ddmax`) | rad/s |
| QP | Problema cuadrático: lo que resuelve el MPC en cada $T_s$ | – |
| $a_y$ | Aceleración lateral ($\approx v_x r$), en g | g |
| e medio / e máx | Media y máximo de $\lvert e_y \rvert$ en la vuelta (sin los 2 primeros s) | m |
| $d\delta/dt$ | Velocidad del volante (entre pasos de 2 ms o en ventanas de 50 ms) | rad/s |
| t cálculo | Tiempo que tarda el controlador en cada llamada | ms |

Lista completa, con el nombre de cada variable en el código: [nomenclatura](nomenclatura.md).
</details>

> Fuente principal: `mpc/LEEME_MPC.md` (§2 niveles, §3 resultados) y `apuntes_control_lateral/seccion5_mpc.md`.

## 1. Qué añade el MPC al LQR
> ✍️ 3–4 líneas: horizonte, previsión de curvatura, restricciones explícitas. Mismo modelo interno que el LQR ([05](05_modelo_propuesto.md) §1).

## 2. Nivel 1: previsión de la curva
- **Qué quería probar:** ✍️
- **Qué hice:** `previewCurvatura.m`, `pruebaNivel1_preview.m`
- **Figura:** `figuras/fig_nivel1_preview.png` · `figuras/fig_pista_y_curvatura.png`
- **Pruebas y ajustes:** ✍️ sin previsión (κ constante): e máx 0,058 → 0,067 m.
- **Qué aprendí:** ✍️

## 3. Nivel 2: predicción en una fórmula
- **Qué quería probar:** ✍️
- **Qué hice:** `matricesPrediccion.m` (X = Φ·x₀ + Γ·U + …), `pruebaNivel2_prediccion.m`
- **Figura:** ⏳ pendiente, genérala con `pruebaNivel2_prediccion.m`
- **Pruebas y ajustes:** ✍️ comprobaste la predicción contra simulación paso a paso (si lo hiciste).
- **Qué aprendí:** ✍️

## 4. Nivel 3: MPC sin restricciones frente a LQR
- **Qué quería probar:** ✍️
- **Qué hice:** `equilibrioCurva.m`, `construirQP_MPC.m`, `pruebaNivel3_MPCvsLQR.m`
- **Figura:** `figuras/fig_E3_8ms.png`
- **Pruebas y ajustes:** ✍️ T_s = 0,02 s y N = 25: 0,045 m; S = 0: mismo error, volante al doble de rápido.
- **Qué aprendí:** ✍️ Igual error medio; pico 0,058 vs 0,027 m a 8 m/s. Explica por qué (modelo lineal en la horquilla, T_s = 50 ms).

## 5. Nivel 4: restricciones de volante y de agarre
- **Qué quería probar:** ✍️
- **Qué hice:** `resolverQP.m`, `pruebaNivel4_restricciones.m` (+ agarre como restricción blanda)
- **Figura:** ⏳ pendiente (e máx frente a v: LQR / MPC / MPC + agarre)
- **Pruebas y ajustes:** ✍️ Δδ_max = 1 rad/s a 9 m/s: mismo error, 0 % saturación; tiempo de cálculo con y sin restricciones.
- **Qué aprendí:** ✍️ Las de volante no se activan; la de agarre quita la saturación a 9–10 m/s, pero el error sigue cerca de 1 m.
