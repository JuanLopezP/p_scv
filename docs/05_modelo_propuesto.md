# 05. Modelo propuesto: control lateral con modelo interno

> La planta `pasoDinamico(z, u, p, dt)` no se modifica. La mejora está en los controladores laterales, que llevan su propio modelo interno.

## 1. Modelo interno: bicicleta en errores
> ✍️ Estado `[e_y, ė_y, e_ψ, ė_ψ]`, hipótesis (v constante, ángulos pequeños, neumático lineal) y discretización. Fuente: `PROCEDIMIENTO_LQR.md` §3, `apuntes_control_lateral/seccion3_bicicleta_errores.md`.

**Validación:** `figuras/validacion_modelo.png`
> ✍️ Dónde acierta y dónde falla (≈ 35 % en la horquilla, neumático saturado).

> Desarrollo completo de la deducción: [`anexos/B_apuntes_estudio.md`](anexos/B_apuntes_estudio.md) §3.

## 2. Controladores implementados

| Documento | Contenido |
|---|---|
| [05a](05a_pure_pursuit_y_stanley.md) | Línea base geométrica: Pure Pursuit y Stanley |
| [05b](05b_lqr_por_niveles.md) | LQR, niveles N0 → N4 |
| [05c](05c_mpc_por_niveles.md) | MPC, niveles 1 → 4 |

Plantilla y convenciones de estos documentos: [README de docs](README.md).
