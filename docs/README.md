# Documentación del proyecto

Memoria del proyecto en documentos cortos (≈ 5 min de lectura cada uno). El detalle por niveles está en `04a`–`04d`.

| Documento | Contenido |
|---|---|
| [00_estado](00_estado.md) | Qué está hecho, qué falta, próxima entrega |
| [01_analisis_planta](01_analisis_planta.md) | La planta `pasoDinamico` del profesor |
| [01b_pruebas_base](01b_pruebas_base.md) | Pruebas E1–E5: qué interviene y qué se ha modificado |
| [02_limitaciones](02_limitaciones.md) | Hipótesis y limitaciones de la planta base |
| [03_alternativas_y_eleccion](03_alternativas_y_eleccion.md) | Alternativas de mejora con criterios ponderados y por qué control lateral |
| [04_modelo_propuesto](04_modelo_propuesto.md) | Modelo interno (bicicleta en errores) e índice de controladores |
| ↳ [04a](04a_pure_pursuit_y_stanley.md) · [04b](04b_lqr_por_niveles.md) · [04c](04c_mpc_por_niveles.md) | Pure Pursuit y Stanley · LQR N0–N4 · MPC 1–4 |
| ↳ [04d](04d_perfil_velocidad.md) | Perfil de velocidad y E5 a tres vueltas |
| [05_validacion_resultados](05_validacion_resultados.md) | Comparativa, cierre del LQR, E5 y conclusiones |
| [nomenclatura](nomenclatura.md) | Qué es cada símbolo, cómo se llama en el código y sus unidades |
| [referencias](referencias.md) | Bibliografía |
| [anexos/A_mapa_codigo](anexos/A_mapa_codigo.md) | Qué hace cada archivo de `matlab/` |
| [anexos/B_apuntes_estudio](anexos/B_apuntes_estudio.md) | Apuntes de estudio (PP, Stanley, modelo en errores, LQR, MPC) |

Las figuras de estos documentos están en [`figuras/`](figuras/). Las que generan los scripts de cierre se enlazan desde `matlab/figuras_*`.

## Plantilla de cada nivel (media página como máximo)

1. **Qué quería probar:** una frase.
2. **Qué hice:** el cambio respecto al nivel anterior, con el archivo `.m`.
3. **Figura / tabla:** la prueba.
4. **Pruebas y ajustes:** variantes, barridos y fallos, cada uno en una línea: *qué cambié → qué pasó → por qué*. Es lo que demuestra la profundidad: resúmelo, pero no lo recortes.
5. **Qué aprendí:** el resultado (con número) y, aparte, tu opinión.

**Convenciones:** E3 a 7–10 m/s; se descartan los 2 primeros segundos; error del CG medido con `errorLateral`. Distinguir siempre *resultado* de *opinión*. Los huecos pendientes de redactar llevan ✍️.
