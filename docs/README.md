# Documentación del proyecto

Memoria del proyecto en documentos cortos (≈ 5 min de lectura cada uno). El detalle por niveles está en `04a`–`04d`.

| Documento | Contenido |
|---|---|
| [01_analisis_planta](01_analisis_planta.md) | La planta `pasoDinamico` del profesor |
| [01b_pruebas_base](01b_pruebas_base.md) | Pruebas E1–E5: qué interviene y qué se ha modificado |
| [02_limitaciones](02_limitaciones.md) | Hipótesis y limitaciones de la planta base |
| [03_alternativas_y_eleccion](03_alternativas_y_eleccion.md) | Alternativas de mejora con criterios ponderados y por qué control lateral |
| [04_modelo_propuesto](04_modelo_propuesto.md) | Modelo interno (bicicleta en errores) e índice de controladores |
| ↳ [04a](04a_pure_pursuit_y_stanley.md) · [04b](04b_lqr_por_niveles.md) · [04c](04c_mpc_por_niveles.md) | Pure Pursuit y Stanley · LQR N0–N4 · MPC 1–4 |
| ↳ [04d](04d_perfil_velocidad.md) | Perfil de velocidad y E5 a tres vueltas |
| [05_validacion_resultados](05_validacion_resultados.md) | Comparativa de los cuatro controladores, robustez del LQR, E5, perfil y conclusiones |
| [nomenclatura](nomenclatura.md) | Qué es cada símbolo, cómo se llama en el código y sus unidades |
| [referencias](referencias.md) | Bibliografía |
| [anexos/A_mapa_codigo](anexos/A_mapa_codigo.md) | Qué hace cada archivo de `matlab/` |
| [anexos/B_deduccion_modelo_errores](anexos/B_deduccion_modelo_errores.md) | Deducción del modelo en errores (de las fuerzas a A, B, E) |

Las figuras de estos documentos están en [`figuras/`](figuras/). Las que generan los scripts de cierre se enlazan desde `matlab/figuras_*`.

**Convenciones:** E3 a 7–10 m/s; se descartan los 2 primeros segundos; error del CG medido con `errorLateral`. Se distingue siempre *resultado* de *opinión*.
