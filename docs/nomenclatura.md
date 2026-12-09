# Nomenclatura

Qué es cada símbolo, cómo se llama en el código y en qué unidades va. Convención de signos de `pasoDinamico`: ángulos positivos en sentido antihorario y $\delta > 0$ gira a la izquierda.

## 1. Planta (`pasoDinamico`)

| Símbolo | Qué es | En el código | Unidad |
|---|---|---|---|
| $X, Y$ | Posición del CG en ejes globales (mapa) | `z(1)`, `z(2)` | m |
| $\psi$ | Orientación del coche (hacia dónde apunta) | `z(3)` | rad |
| $v_x, v_y$ | Velocidad longitudinal y lateral, en ejes del coche | `z(4)`, `z(5)` | m/s |
| $r$ | Velocidad de guiñada (lo rápido que gira el coche sobre sí mismo) | `z(6)` | rad/s |
| $F_x$ | Fuerza longitudinal total (tracción > 0, freno < 0) | `u(1)` | N |
| $\delta$ | Ángulo de la dirección (rueda delantera) | `u(2)` | rad |
| $m,\ I_z$ | Masa y momento de inercia de guiñada | `p.m`, `p.Iz` | kg, kg·m² |
| $l_d,\ l_t$ | Distancia del CG al eje delantero y al trasero | `p.ld`, `p.lt` | m |
| $C_d,\ C_t$ | Rigidez de deriva por eje (delantero, trasero) | `p.Cad`, `p.Cat` | N/rad |
| $\alpha$ | Ángulo de deriva del neumático | (interno) | rad |
| $\mu$ | Coeficiente de adherencia (límite de fuerza: $\mu F_z$) | `p.mu_d`, `p.mu_t` | – |
| $dt$ | Paso de integración (Euler) | `p.dt` | s |
| $\delta_{max}$ | Tope de la dirección | `p.delta_max` | rad |

## 2. Pista y errores (modelo interno, `04`)

| Símbolo | Qué es | Unidad |
|---|---|---|
| $\psi_{ref}$ | Dirección de la pista en el punto más cercano | rad |
| $\kappa$ | Curvatura de la pista ($\kappa = 1/R$; 0 en recta) | 1/m |
| $e_y$ | Error lateral: distancia del CG a la línea central ($> 0$ a la izquierda). **Dónde estoy** | m |
| $e_\psi$ | Error de orientación: $\psi - \psi_{ref}$. **Hacia dónde voy** respecto a la pista | rad |
| $\dot e_y,\ \dot e_\psi$ | Lo rápido que crecen esos errores ($\dot e_\psi = r - \dot\psi_{ref}$) | m/s, rad/s |
| $\dot\psi_{ref} = v_x\kappa$ | Perturbación: lo rápido que gira la pista al avanzar. La impone la pista, no el control | rad/s |
| $x$ | Estado del modelo interno: $[e_y,\ \dot e_y,\ e_\psi,\ \dot e_\psi]$ | – |
| $A, B$ ($A_d, B_d$) | Matrices del modelo lineal, continuo (y discreto) | – |
| $a_y$ | Aceleración lateral ($\approx v_x r$); se da en g | m/s² |

## 3. Controladores

| Símbolo | Qué es | En el código |
|---|---|---|
| $L_d$ | Pure Pursuit: distancia de anticipación, $L_d = L_{d0} + k_{Ld}\,v_x$ | `p.Ld0`, `p.kLd` |
| $k,\ k_s$ | Stanley: ganancia del error lateral y término de suavizado a baja velocidad | `p.k_st`, `p.ks_st` |
| $Q$ | LQR/MPC: peso de cada error en el coste (más grande = se corrige más) | `p.lqr.Q`, `p.mpc.Q` |
| $R$ | LQR/MPC: peso del volante en el coste (más grande = volante más suave) | `p.lqr.R`, `p.mpc.R` |
| $K$ | Ganancia del LQR: $\delta = -K x\ (+\ \delta_{ff})$ | `K` |
| $P$ | Solución de la ecuación de Riccati (de ella sale $K$) | – |
| $\delta_{ff}$ | Prealimentación: volante que pide la curva aunque no haya error (N2) | `p.lqr.usar_ff` |
| $T_s$ | Periodo del MPC (cada cuánto recalcula) | `p.mpc.Ts` |
| $N$ | Horizonte del MPC en pasos ($N T_s$ = segundos que mira al futuro) | `p.mpc.N` |
| $S$ | MPC: peso de los cambios de volante $\Delta\delta$ (suavidad) | `p.mpc.S` |
| $\Delta\delta_{max}$ | MPC: máxima velocidad de la dirección | `p.mpc.ddmax` |

## 4. Métricas

| Símbolo | Qué es |
|---|---|
| e medio / e máx | Media y máximo de $\lvert e_y \rvert$ en la vuelta, descartando los 2 primeros segundos |
| $d\delta/dt$ | Velocidad del volante. Medida entre pasos de planta (2 ms) o en ventanas de 50 ms |
| δ sat. [%] | Porcentaje del tiempo con el volante en el tope $\delta_{max}$ |
