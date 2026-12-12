# 04. Modelo propuesto: control lateral con modelo interno

<details>
<summary>Leyenda de símbolos de este documento (clic para abrir)</summary>

| Símbolo | Qué es | Unidad |
|---|---|---|
| $X, Y$ | Posición del CG en el mapa (ejes globales) | m |
| $\psi$ | Orientación del coche: hacia dónde apunta | rad |
| $v_x$ | Velocidad longitudinal del coche | m/s |
| $r$ | Velocidad de guiñada: lo rápido que gira el coche sobre sí mismo | rad/s |
| $\delta$ | Ángulo de la dirección (> 0 gira a la izquierda) | rad |
| $x$ | Estado del modelo interno: $[e_y,\ \dot e_y,\ e_\psi,\ \dot e_\psi]$ | – |
| $e_y$ | Error lateral: distancia del CG al centro de la pista (> 0 a la izquierda). *Dónde estoy* | m |
| $e_\psi$ | Error de orientación $\psi - \psi_{ref}$. *Hacia dónde voy* respecto a la pista | rad |
| $\dot e_y,\ \dot e_\psi$ | Lo rápido que crecen los errores ($\dot e_\psi = r - \dot\psi_{ref}$) | m/s, rad/s |
| $\psi_{ref}$ | Dirección de la pista en el punto más cercano | rad |
| $\kappa$ | Curvatura de la pista, $1/R$ (0 en recta) | 1/m |
| $\dot\psi_{ref} = v_x\kappa$ | Perturbación: lo rápido que gira la pista al avanzar. La impone la pista, no el control | rad/s |
| $A, B$ · $A_d, B_d$ | Matrices del modelo lineal, continuo y discreto | – |
| $dt$ | Paso de integración de la planta (`p.dt` = 0,002) | s |
| $K$ | Ganancia del LQR: $\delta = -K x + \delta_{ff}$ | – |
| QP | Problema cuadrático: lo que resuelve el MPC en cada $T_s$ | – |
| $a_y$ | Aceleración lateral ($\approx v_x r$), en g | g |

Lista completa, con el nombre de cada variable en el código: [nomenclatura](nomenclatura.md).
</details>

> En todo momento la planta `pasoDinamico(z, u, p, dt)` se mantiene intacta. Las mejoras que se proponen se encuentran en los controladores laterales, que llevan su propio modelo interno.

## 1. Modelo interno: bicicleta en errores

### 1.1. Por qué un modelo distinto de la planta

Se utiliza un modelo simplificado: es igual que la planta `pasoDinamico`, pero linealizado y escrito en otras coordenadas (errores respecto a la pista). Esto se hace por tres razones principalmente:

- **LQR y MPC necesitan un modelo lineal** $x_{k+1} = A\,x_k + B\,u_k$, y `pasoDinamico` no lo es al tener la saturación del neumático, las derivas divididas entre $v_x$, los productos $v_y r$ y $v_x r$ y los $\sin\psi$, $\cos\psi$ en las derivadas de $X$ e $Y$.
- **Las coordenadas del objetivo.** El objetivo del LQR es llevar el estado a $x = 0$. Si lo estudiamos en coordenadas globales $(X, Y, \psi)$, $x = 0$ implica irse al origen del mapa y no mantenerse sobre la pista, y el objetivo cambia en cada instante: hay una $X$, $Y$ y $\psi$ deseadas distintas en cada punto. Con el modelo de bicicleta en errores, en cambio, el objetivo es siempre $x = 0$ (estar sobre la pista) y la pista solo entra por su curvatura $\kappa$.
- **El coste de cálculo.** Con un modelo lineal es mucho más sencillo calcular la $K$ del LQR y el QP del MPC.

### 1.2. Estado e hipótesis

- **Estado:** $x = [e_y,\ \dot e_y,\ e_\psi,\ \dot e_\psi]$, con $e_y > 0$ a la izquierda y el error de orientación $e_\psi = \psi - \psi_{ref}$. **Entrada:** $\delta$. **Perturbación (lo rápido que gira la pista):** $\dot\psi_{ref} = v_x\,\kappa$.
- **Hipótesis.** El precio a pagar son tres hipótesis:
  - Velocidad constante.
  - Ángulos pequeños.
  - Neumático lineal.
- **Discretización.** Utilizo Euler: estado siguiente = estado actual + derivada × tiempo. Así sé dónde estaré dentro de un paso, que es lo que necesitan el LQR y el MPC para trabajar. Esto supone que el estado cambia al mismo ritmo durante todo el paso. Con pasos pequeños es casi exacto, pero con pasos grandes da error. Por eso el LQR (niveles 0 a 3) usa Euler con pasos de 0,002 s, y el MPC usa un cálculo exacto (`expm`) porque su paso es de 0,05 s, 25 veces más grande.

### 1.3. Validación frente a la planta

`validarModeloErrores.m`: lazo abierto a 8 m/s, recta, $\delta$ senoidal. Se compara $r$ del modelo con $r$ de `pasoDinamico`.

| Amplitud de δ | $a_y$ máx. | Error en $r$ |
|---|---|---|
| 0,02 rad | 0,08 g | 0,3 % |
| 0,45 rad | 1,42 g (satura) | 37 % |

![Validación del modelo](figuras/validacion_modelo.png)

El modelo es casi exacto mientras el neumático es lineal, y llega a errores de hasta un 37 % cuando satura. En la pista eso pasa en la curva más cerrada. El ajuste de ganancias (N4) corrige la hipótesis de velocidad constante, pero no la saturación.

> Fuentes: Tema 2.2, diap. 28 (bicicleta lineal); Rajamani (2012), cap. 2, §2.3 y §2.5 (externa). Desarrollo completo de la deducción: [Anexo B](anexos/B_deduccion_modelo_errores.md).

## 2. Controladores implementados

| Documento | Contenido |
|---|---|
| [04a](04a_pure_pursuit_y_stanley.md) | Línea base geométrica: Pure Pursuit y Stanley |
| [04b](04b_lqr_por_niveles.md) | LQR, niveles N0 → N4 |
| [04c](04c_mpc_por_niveles.md) | MPC, niveles 1 → 4 |
| [04d](04d_perfil_velocidad.md) | Perfil de velocidad (control longitudinal) y E5 a tres vueltas |

Convenciones de estos documentos: [README de docs](README.md).
