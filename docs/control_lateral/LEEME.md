# Documentación del control lateral (esqueletos)

Cuatro documentos cortos. Tú redactas los huecos ✍️; luego los reviso.

| Archivo | Contenido | Encaja en `docs/` |
|---|---|---|
| `1_analisis_y_eleccion.md` | Por qué control lateral | 02, 03, 04 |
| `2_pure_pursuit_y_stanley.md` | Línea base geométrica | 06 §1–5 (ya escrito) |
| `3_lqr_por_niveles.md` | LQR N0 → N4 y cierre | 05 (modelo) + 06 |
| `4_mpc_y_comparativa.md` | MPC niveles 1–4, comparativa, E5, conclusiones | 05 + 06 |

**Plantilla de cada nivel (media página como máximo):**
1. **Qué quería probar:** una frase.
2. **Qué hice:** el cambio respecto al nivel anterior, con el archivo `.m`.
3. **Figura / tabla:** la prueba.
4. **Pruebas y ajustes:** variantes, barridos y fallos que hiciste para entenderlo, cada uno en una línea: *qué cambié → qué pasó → por qué*. Es lo que muestra la profundidad: no lo recortes, pero sí resúmelo.
5. **Qué aprendí:** resultado (con número) y, aparte, tu opinión.

**Convenciones:** E3 a 7–10 m/s, se descartan los 2 primeros segundos, error del CG con `errorLateral`. Distingue siempre *resultado* de *opinión*.

`figuras/` contiene copias de las figuras que aún no están en el repo. Las que ya están se enlazan desde `matlab/figuras_*`.
