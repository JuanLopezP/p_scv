# 1. Análisis de la planta y elección de la línea

> Objetivo: en 2 páginas, que el lector entienda por qué mejorar el **control lateral** y no otra cosa. El detalle está en `01_analisis_planta.md`; aquí solo se resume.

## 1.1 Qué tenía la planta base
> ✍️ 4–5 líneas: modelo de bicicleta, neumático lineal con saturación, Euler con `dt`. Remite a `01_analisis_planta.md` §2, §5, §6.

## 1.2 Limitaciones que importan para las pruebas
| Limitación | Prueba afectada | Consecuencia |
|---|---|---|
| ✍️ | | |
| ✍️ | | |

> ✍️ Saca 3–4 filas del §8 de `01_analisis_planta.md`. **Reescribe §8.6** para control lateral (no la escalera del neumático).

## 1.3 Alternativas y elección
| Alternativa | Impacto (5) | Viabilidad (5) | Compatibilidad (4) | Aprendizaje (4) | Bibliografía (3) | Total |
|---|---|---|---|---|---|---|
| Control lateral | | | | | | |
| Tracción / TCS | | | | | | |
| ✍️ otra | | | | | | |

> ✍️ Cada nota con una frase de justificación debajo de la tabla. Nada arbitrario.

## 1.4 Por qué control lateral (1 página)
> ✍️ La idea clave: los geométricos ignoran la deriva, que crece con v²/R. Apóyate en el barrido PP 5–11 m/s (codo a 8–9 m/s) y en el límite de agarre ≈ 8,3 m/s en la horquilla.
> ✍️ Una frase honesta: más realismo o mejor control no crea agarre.

**Pruebas que hice antes de elegir:**
- ✍️ Barrido PP 5–11 m/s: dónde aparece el codo y por qué.
- ✍️ `experimentos/exp01_motor_vs_agarre.m` y `analisis/limites_agarre_motor.py`: qué limita antes, motor o agarre.
- ✍️ Lo que probaste de tracción (`traccion/demoTCS_rueda.m`) y por qué quedó como secundaria.

## 1.5 Hoja de ruta
PP → Stanley → LQR (N0–N4) → MPC (1–4) → E5 con sensores.
> ✍️ 2–3 líneas: qué añade cada peldaño. Fuente: `apuntes_control_lateral/comparativa_escalera.md` §3.
