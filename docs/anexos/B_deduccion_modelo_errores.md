# Anexo B. Deducción del modelo de bicicleta lineal en errores

Este anexo desarrolla el modelo que usan el LQR ([04b](../04b_lqr_por_niveles.md)) y el MPC ([04c](../04c_mpc_por_niveles.md)): cómo se pasa de las fuerzas de los neumáticos a las matrices $A$, $B$ y $E$. El resumen está en el [04](../04_modelo_propuesto.md).

## 1. Idea

El objetivo es predecir qué va a ocurrir, para que el controlador use esa predicción para llevar a cero los errores lateral ($e_y$) y de rumbo ($e_\psi$).

## 2. Física

Al girar la dirección, primero cambian las velocidades del error lateral y del rumbo. Después eso se traduce en un cambio en el rumbo y, finalmente, en el error lateral, que se reduce.

Ejemplo: como el modelo es lineal, si con 2° de volante consigo 21 cm de desplazamiento lateral en 0,5 s, con 4° tendré 42 cm en el mismo tiempo.

El giro del volante hace que aparezca una fuerza lateral, que es la que desencadena todo. Pero hay un límite, que lo da el agarre: el neumático satura y, por mucho más que gire, no da más fuerza lateral. El modelo lineal no conoce ese límite, y por eso solo funciona lejos de él.

## 3. Deducción

**Hipótesis**
- $v_x$ constante durante la predicción (se actualiza en cada paso → modelo que cambia con la velocidad).
- Ángulos pequeños; neumático **lineal**, $F_y = C\,\alpha$ (**sin** la saturación de `pasoDinamico`).
- $C_d, C_t$: rigidez de deriva **por eje** (`p.Cad`, `p.Cat`). *Ojo: Rajamani usa $2C_\alpha$ por rueda.*

**Paso 1. Bicicleta lineal en $[v_y,\ r]$** (la misma física que `pasoDinamico`, sin saturar):

$$
\dot v_y = -\frac{C_d + C_t}{m\,v_x}\,v_y + \left(\frac{-C_d l_d + C_t l_t}{m\,v_x} - v_x\right) r + \frac{C_d}{m}\,\delta
$$

$$
\dot r = \frac{-C_d l_d + C_t l_t}{I_z\,v_x}\,v_y - \frac{C_d l_d^2 + C_t l_t^2}{I_z\,v_x}\,r + \frac{C_d\,l_d}{I_z}\,\delta
$$

**Paso 2. Cambio a errores** (definición de los errores): $\dot e_y = v_y + v_x e_\psi$, $\;\dot e_\psi = r - \dot\psi_{ref}$, con $\dot\psi_{ref} = v_x\,\kappa$.

**Resultado:** estado $x = [\,e_y,\ \dot e_y,\ e_\psi,\ \dot e_\psi\,]^T$

$$
\dot x = A\,x + B\,\delta + E\,\dot\psi_{ref}
$$

$$
A=\begin{bmatrix}
0 & 1 & 0 & 0\\[2pt]
0 & -\dfrac{C_d+C_t}{m v_x} & \dfrac{C_d+C_t}{m} & \dfrac{-C_d l_d + C_t l_t}{m v_x}\\[8pt]
0 & 0 & 0 & 1\\[2pt]
0 & -\dfrac{C_d l_d - C_t l_t}{I_z v_x} & \dfrac{C_d l_d - C_t l_t}{I_z} & -\dfrac{C_d l_d^2 + C_t l_t^2}{I_z v_x}
\end{bmatrix}
$$

$$
B=\begin{bmatrix} 0 \\ \dfrac{C_d}{m} \\ 0 \\ \dfrac{C_d\, l_d}{I_z} \end{bmatrix}
\qquad
E=\begin{bmatrix} 0 \\ \dfrac{-C_d l_d + C_t l_t}{m v_x} - v_x \\ 0 \\ -\dfrac{C_d l_d^2 + C_t l_t^2}{I_z v_x} \end{bmatrix}
$$

La matriz B tiene ceros en el error lateral y en el error de rumbo ya que los cambios en la dirección no producen cambios inmediatos en esas variables. Los cambios ocurren en los siguientes instantes de la simulación. 

**Paso 3. Discretización.** Se hace de dos formas, según el paso:

- **LQR N0–N3** (`modeloEuler.m`), con Euler y el mismo $\Delta t$ = 2 ms que `pasoDinamico`:

$$
x_{k+1} = A_d\,x_k + B_d\,\delta_k + E_d\,\dot\psi_{ref,k},\qquad A_d \approx I + A\,\Delta t,\quad B_d \approx B\,\Delta t,\quad E_d \approx E\,\Delta t
$$

- **LQR N4 y MPC** (`modeloErrores.m`), de forma exacta con retención de orden cero, usando la exponencial de matriz (`expm`). El N4 la usa con el paso de la planta (2 ms), donde da casi lo mismo que Euler. El MPC la necesita porque trabaja con $T_s$ = 50 ms, y con un paso tan largo Euler ya no vale (ver [01](../01_analisis_planta.md) §5):

$$
\exp\!\left(\begin{bmatrix} A & [B\ E] \\ 0 & 0 \end{bmatrix} T_s\right) = \begin{bmatrix} A_d & [B_d\ E_d] \\ 0 & I \end{bmatrix}
$$

| Símbolo | Significado | Unidades |
|---|---|---|
| $e_y,\ \dot e_y$ | Error lateral y su derivada | m, m/s |
| $e_\psi,\ \dot e_\psi$ | Error de rumbo y su derivada | rad, rad/s |
| $C_d,\ C_t$ | Rigidez de deriva eje delantero / trasero | N/rad |
| $l_d,\ l_t$ | Distancia CG–eje delantero / trasero | m |
| $m,\ I_z$ | Masa, inercia en guiñada | kg, kg·m² |
| $\kappa$ | Curvatura de la trayectoria | 1/m |
| $\dot\psi_{ref}$ | Giro que "pide" la pista (perturbación conocida) | rad/s |

## 4. Relación con el código MATLAB

- Mismos parámetros que `pasoDinamico`: `p.m, p.Iz, p.ld, p.lt, p.Cad, p.Cat`.
- Los errores $x$ y la curvatura $\kappa$ se calculan en `erroresSeguimiento` a partir de la pista; los usa `controlLateralLQR`.
- Lo que tiene `pasoDinamico` y este modelo no: la saturación de las fuerzas laterales con el agarre ($\mu F_z$) y la velocidad corregida `vx_c = max(vx, 1)`.
- Riesgo de integración: ninguno, el modelo vive dentro del controlador; la planta no se toca.

## 5. Fuentes

- Tema 2.2, *Neumáticos y dinámica lateral* (D. Rodríguez), modelo de bicicleta.
- P2, *Modelo de bicicleta* (D. Rodríguez).
- **Externa:** Rajamani, R. (2012). *Vehicle Dynamics and Control*, 2ª ed., Springer. Cap. 2, secciones 2.3 (bicicleta) y 2.5 (modelo en errores).
