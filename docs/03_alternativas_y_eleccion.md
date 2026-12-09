# 03. Alternativas de mejora y elección: control lateral

## 1. Alternativas y elección
| Alternativa | Impacto (5) | Viabilidad (5) | Compatibilidad (4) | Aprendizaje (4) | Bibliografía (3) | Total |
|---|---|---|---|---|---|---|
| Control lateral | | | | | | |
| Tracción / TCS | | | | | | |
| ✍️ otra | | | | | | |

> ✍️ Cada nota con una frase de justificación debajo de la tabla. Nada arbitrario.

## 2. Por qué control lateral
> ✍️ La idea clave: los geométricos ignoran la deriva, que crece con v²/R. Apóyate en el barrido PP 5–11 m/s (codo a 8–9 m/s) y en el límite de agarre ≈ 8,3 m/s en la horquilla.
> ✍️ Una frase honesta: más realismo o mejor control no crea agarre.

**Pruebas que hice antes de elegir:**
- ✍️ Barrido PP 5–11 m/s: dónde aparece el codo y por qué.
- ✍️ `experimentos/exp01_motor_vs_agarre.m` y `analisis/limites_agarre_motor.py`: qué limita antes, motor o agarre.
- ✍️ Lo que probaste de tracción (`traccion/demoTCS_rueda.m`) y por qué quedó como secundaria.

## 3. Alternativa descartada: modelo de neumático más completo (tracción)

> Movido desde `01_analisis_planta.md` §4.5.

### 3.1. Comparación con modelos más completos

| Modelo | Qué describe | Fuente | ¿En la planta P2? |
|---|---|---|---|
| Lineal con saturación | $F_y = C_\alpha\,\alpha$ hasta $\mu F_z$ | Tema 2.2, diap. 27 | Sí |
| Pacejka (Magic Formula) | Curva completa $F(\alpha)$ o $F(\kappa)$ con pico y caída | Tema 2.2, diap. 11–14 | No |
| Burckhardt | $\mu(\sigma)$ longitudinal según el firme | Tema 3.2, diap. 6 | No |
| Elipse de fricción | Límite combinado $F_x$–$F_y$ | Tema 2.2, diap. 19 | No |

Magic Formula (forma general):

$$
F = D\,\sin\!\Big(C\,\arctan\big(B\,x - E\,(B\,x - \arctan(B\,x))\big)\Big)
$$

Burckhardt:

$$
\mu(\sigma) = c_1\left(1 - e^{-c_2\,\sigma}\right) - c_3\,\sigma
$$

| Firme | $c_1$ | $c_2$ | $c_3$ | $\mu_{\max}$ | $\sigma$ del pico |
|---|---:|---:|---:|---:|---:|
| Asfalto seco | 1,2801 | 23,99 | 0,52 | ≈ 1,17 | ≈ 0,17 |
| Asfalto mojado | 0,857 | 33,822 | 0,347 | ≈ 0,80 | ≈ 0,13 |

Elipse de fricción (círculo si $\mu_x = \mu_y$):

$$
\sqrt{F_x^2 + F_y^2} \le \mu\,F_z
$$

### 3.2. Ventajas e inconvenientes de modelos más completos

| Nivel | Modelo | Estados nuevos | Parámetros nuevos | Ventaja principal | Inconveniente principal |
|---|---|---|---|---|---|
| 0 | Lineal + saturación (P2) | — | — | Simple y robusto | Tracción ideal; sin interacción Fx–Fy |
| 1 | + Elipse de fricción por eje | — | reparto de Fx | Penaliza acelerar en curva | Hay que elegir qué fuerza se prioriza |
| 2 | + Transferencia longitudinal | — | `h` | Fz realista al acelerar y frenar | `h` no viene en la P2 (hipótesis) |
| 3 | + Rueda con Burckhardt | ω por eje (+2) | `J`, `r_r`, c1–c3 | Aparece σ: permite un TCS | Cambia z; dinámica rápida (¿dt?) |
| 4 | Pacejka combinado | igual que 3 | B, C, D, E por eje | Curva completa Fx y Fy con pico | Coeficientes sin datos de neumático |
