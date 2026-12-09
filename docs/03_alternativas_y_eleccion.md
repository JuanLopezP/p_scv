# 03. Alternativas de mejora y elección: control lateral

## 1. Alternativas y elección

Cada alternativa tiene una nota del 1 al 5 por criterio, multiplicada por su peso. El máximo es 105.

| Criterio (peso) | Control lateral | Perfil de velocidad | Tracción / TCS |
|---|:---:|:---:|:---:|
| Impacto en las pruebas (×5) | ●●●●○ | ●●●●○ | ●●○○○ |
| Viabilidad (×5) | ●●●●● | ●●●●○ | ●●○○○ |
| Compatibilidad con la planta (×4) | ●●●●● | ●●●●● | ●●○○○ |
| Aprendizaje (×4) | ●●●●● | ●●○○○ | ●●●●○ |
| Bibliografía (×3) | ●●●●○ | ●●○○○ | ●●●●○ |
| **Total (de 105)** | **97** ✅ | 74 | 56 |

- **Control lateral:** mejora E3 y E5 sin tocar la planta y permite pasar de PP y Stanley a LQR y MPC. No tiene un 5 en impacto porque no crea agarre (§2).
- **Perfil de velocidad:** también mejora E3 sin tocar la planta, pero aporta poca teoría de control nueva. Queda como siguiente paso ([`05`](05_validacion_resultados.md)).
- **Tracción / TCS:** en E1 el motor (2500 N) limita antes que el agarre (≈ 3300 N), así que un TCS casi no actuaría. 

## 2. Por qué control lateral

Antes de elegir estuve buscando qué podía hacer relacionado con la agricultura de precisión, sobre todo con los tractores autónomos. Trabajar en los neumáticos no tenía mucho que ver, porque los tractores no trabajan sobre asfalto, y además no me llamaba la atención. Por eso elegí el control lateral.

Un tractor autónomo sigue la trazada del GPS solo con giros de la dirección. No se desvía por ir rápido, sino por el terreno. Una ladera o un suelo húmedo lo hacen deslizar de lado, el lastre que ejerce un apero lo empuja de lado y en pendiente se inclina la antena del GPS. El controlador tiene que corregir para volver a ponerlo en su sitio aunque el entorno de trabajo sea desestructurado.

El monoplaza tiene el mismo problema: seguir una trayectoria moviendo solo el volante a pesar de una perturbación. En el coche esa perturbación es la deriva de los neumáticos, que crece con $v^2/R$. En los dos casos se usan los mismos controladores (Pure Pursuit, Stanley, LQR y MPC).

Esto se ve con el Pure Pursuit de la base en E3 ([`04a`](04a_pure_pursuit_y_stanley.md) §2). El error máximo se queda en unos 0,6 m entre 7 y 10 m/s, pero a 11 m/s llega a −1,15 m porque el neumático satura y el coche se abre. Eso sí, ningún controlador crea agarre.

## 3. Alternativa descartada: neumático más completo y TCS

Para la tracción habría tenido que ampliar la planta por niveles:

| Nivel | Qué añade | Qué exige |
|---|---|---|
| 1 | Elipse de fricción: no se puede acelerar a tope en curva | Repartir `Fx` entre ejes |
| 2 | Transferencia de carga al acelerar y frenar | Altura del CG `h`, que la P2 no da |
| 3 | Rueda con Burckhardt: aparece el deslizamiento y permite un TCS | 2 estados nuevos en `z` y un `dt` menor |
| 4 | Pacejka: curva completa del neumático con pico | Coeficientes que no tenemos |

Fuentes: tema 2.2 (Pacejka, elipse de fricción) y tema 3.2 (Burckhardt, ABS/TCS).
