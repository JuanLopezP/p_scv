# 01. Análisis de la planta base del monoplaza

## 1. Introducción

### 1.1. Contexto del proyecto

Este proyecto se encuentra dentro de la asignatura *Sistemas de Control de Vehículos* del Grado en Ingeniería Electrónica, Robótica y Mecatrónica de la Universidad de Málaga.

Su finalidad es estudiar, modelar y evaluar el comportamiento dinámico de un monoplaza de competición Formula Student Driverless mediante simulación en MATLAB.

Se parte del modelo desarrollado en las prácticas P1 (*Dinámica Longitudinal del Vehículo*), P2 (*Dinámica Lateral del Vehículo*), P3 (*Diseño de controlador ACC*), P4 (*Seguimiento de Trayectoria*) y P5 (*Estimación de estado y frenado de emergencia*).

La P1 introduce el movimiento longitudinal del vehículo y un controlador PI de velocidad. Posteriormente, la P2 amplía la planta incorporando la dinámica lateral mediante dos aproximaciones:

- **Modelo de bicicleta cinemático:** describe el movimiento a partir de relaciones geométricas, sin considerar la deriva de los neumáticos.

- **Modelo de bicicleta dinámico:** incorpora fuerzas laterales de los neumáticos (modelo lineal con saturación), ángulos de deriva y dinámica de guiñada.

Las tres prácticas siguientes no modifican la planta, sino que añaden los módulos que la controlan:

- **P3:** diseña un controlador ACC (*Adaptive Cruise Control*) que calcula la fuerza `Fx` para seguir a un coche líder manteniendo una distancia de seguridad.
- **P4:** introduce el control lateral con un controlador geométrico, el Pure Pursuit, que calcula el ángulo de dirección `delta` a partir de un punto de la trayectoria situado por delante del coche. Es la primera vez que el vehículo controla a la vez la dinámica longitudinal y la lateral.
- **P5:** sustituye el estado real por uno estimado. Un filtro de Kalman extendido (EKF) combina las medidas ruidosas del GPS y de la IMU, y se añade un frenado de emergencia basado en el tiempo hasta la colisión (TTC).

El modelo dinámico de la P2 constituye la planta base sobre la que se estudiará una mejora específica del comportamiento del monoplaza.

### 1.2. Objetivos del análisis

Antes de modificar la planta, es necesario comprender su formulación y las simplificaciones empleadas.

Los objetivos de este documento son:

1. Identificar las variables de entrada, los estados y los parámetros del modelo.
2. Comprender los sistemas de referencia utilizados.
3. Deducir las ecuaciones cinemáticas y dinámicas que describen el movimiento del monoplaza.
4. Analizar el modelo de interacción entre neumáticos y calzada.
5. Estudiar el procedimiento de integración numérica.
6. Identificar las hipótesis y limitaciones de la planta original.
7. Establecer una base teórica para evaluar posibles mejoras.


## 2. Arquitectura de la planta

### 2.1. Descripción general

La planta representa el modelo del sistema físico cuyo comportamiento queremos estudiar y controlar. Esta planta sirve de base para aplicar las diferentes acciones de control que nos permitirán ajustar y a la que acoplaremos el controlador.

El sistema físico que estamos modelando es un monoplaza en el que partimos de un modelo considerablemente básico al que iremos añadiendo complementos que pueden hacer que se mejoren las capacidades o que se empeoren.

La planta nos permite obtener el estado en el que se va a encontrar el vehículo en el instante siguiente de la simulación.

Se nos proporciona dos modelos: 
- Modelo cinemático, basado en relaciones geométricas para describir el movimiento lateral. 
- Modelo dinámico, añade fuerzas laterales y las inercias del vehículo. 

### 2.2. Vector de estados

Los modelos proporcionados utilizan seis variables de estado:

$$
z = \begin{bmatrix}
X \\ Y \\ \psi \\ v_x \\ v_y \\ r
\end{bmatrix}
$$

| Variable | Descripción | Unidad |
|---|---|---|
| `X` | Posición longitudinal global del centro de gravedad | m |
| `Y` | Posición lateral global del centro de gravedad | m |
| `psi` | Orientación del vehículo respecto al sistema global | rad |
| `vx` | Velocidad longitudinal en el sistema del vehículo | m/s |
| `vy` | Velocidad lateral en el sistema del vehículo | m/s |
| `r` | Velocidad angular de guiñada | rad/s |

No podemos confundir entre las posiciones globales `X`, `Y` y las velocidades locales `vx`, `vy`. Estas últimas dependen del eje x e y del chasis.




### 2.3. Vector de entradas

El modelo recibe dos entradas:

$$
u=
\begin{bmatrix}
F_x\\
\delta
\end{bmatrix}
$$

| Variable | Descripción | Unidad |
|---|---|---|
| `Fx` | Fuerza longitudinal solicitada | N |
| `delta` | Ángulo de dirección | rad |

La entrada `Fx` se toma por simplicidad. No tomamos la posición del acelerador para evitar modelar como esto afecta a las revoluciones del motor y el par que este debe entregar. Tampoco tomamos el par entregado por el motor para evitar modelar subsistemas como, la relación de transmisión, el rendimiento, dinámica de rotación de las ruedas o la adherencia del neumático.

La entrada `delta` representa el ángulo de dirección empleado en el modelo de bicicleta.

### 2.4. Parámetros físicos

Los parámetros se agrupan en la estructura `p` y caracterizan las propiedades del monoplaza. Estos se mantienen constantes durante cada ensayo.

| Parámetro MATLAB | Valor P2 | Unidad | Significado |
|---|---:|---|---|
| `p.m` | 230 | kg | Masa |
| `p.g` | 9.81 | m/s² | Gravedad |
| `p.rho` | 1.225 | kg/m³ | Densidad del aire |
| `p.Cd` | 1.0 | — | Coeficiente de resistencia aerodinámica |
| `p.Af` | 1.1 | m² | Área frontal |
| `p.fr` | 0.022 | — | Coeficiente de rodadura |
| `p.ld` | 0.765 | m | Distancia del CG al eje delantero |
| `p.lt` | 0.765 | m | Distancia del CG al eje trasero |
| `p.Iz` | 130 | kg·m² | Inercia de guiñada |
| `p.Cad` | 35000 | N/rad | Rigidez de deriva delantera |
| `p.Cat` | 50000 | N/rad | Rigidez de deriva trasera |
| `p.mu_t` | 1.5 | — | Coeficiente de adherencia trasero |
| `p.mu_d` | 1.425 | — | Coeficiente de adherencia delantero |
| `p.Fx_drive_max` | 2500 | N | Límite de fuerza motriz máxima |
| `p.Fx_brake_max` | 5000 | N | Límite de fuerza de frenado máxima |
| `p.theta` | 0 | rad | Inclinación de la calzada |

Los valores corresponden a la configuración proporcionada en las prácticas como modelo base.

### 2.5. Interfaz y salida de la planta

La función devuelve:

```matlab
z_next
```

con la misma estructura que el vector de estados:
$$

z_{k+1}=
\begin{bmatrix}
X_{k+1}\\
Y_{k+1}\\
\psi_{k+1}\\
v_{x,k+1}\\
v_{y,k+1}\\
r_{k+1}
\end{bmatrix}
$$

La salida nos da los valores de las variables de estado en el siguiente instante en base a como se encontraba y las entradas que están actuando sobre él. Repetir este cálculo durante el tiempo de simulación será lo que nos permita obtener las gráficas con el comportamiento del monoplaza.

---

## 3. Ecuaciones del modelo

### 3.1. Sistemas de referencia

Se usan dos sistemas de ejes:

- **Global (mapa):** fijo en la pista. En él se miden la posición del CG $(X, Y)$ y la orientación $\psi$, que es el ángulo entre el eje $X$ del mapa y el eje longitudinal del coche (positivo en sentido antihorario, o sea, girando a la izquierda).
- **Local (chasis):** va pegado al coche y gira con él. El eje $x$ apunta hacia delante y el eje $y$ hacia la izquierda. En él se miden $v_x$, $v_y$ y las fuerzas de los neumáticos.

Las fuerzas se calculan en ejes del chasis, pero la posición se integra en ejes del mapa. Por tanto hay que girar la velocidad un ángulo $\psi$:

$$
\dot X = v_x\cos\psi - v_y\sin\psi
\qquad
\dot Y = v_x\sin\psi + v_y\cos\psi
\qquad
\dot\psi = r
$$

Ejemplo: si el coche apunta hacia arriba en el mapa ($\psi = 90°$) y va a $v_x = 10$ m/s sin deslizar ($v_y = 0$), queda $\dot X = 0$ y $\dot Y = 10$ m/s. O sea, avanza en el eje $Y$ del mapa aunque en sus propios ejes se mueva "hacia delante".

Este giro es exacto en los dos modelos (usa $\sin$ y $\cos$, sin aproximar).

### 3.2. Modelo cinemático (`pasoCinematico`)

Supone que cada rueda se mueve en la dirección hacia la que apunta, o sea, que no hay deriva ($\alpha = 0$). Con eso el giro sale solo de la geometría del coche:

$$
\beta = \arctan\!\left(\frac{l_t}{L}\tan\delta\right)
\qquad
v_y = v_x\tan\beta
\qquad
r = \frac{v_x}{l_t}\tan\beta
$$

donde $\beta$ es el ángulo entre el eje del chasis y la velocidad del CG y $L = l_d + l_t$ es la batalla.

Ejemplo: con $\delta = 0{,}1$ rad y $v_x = 10$ m/s sale $\beta \approx 0{,}050$ rad y $r \approx 0{,}66$ rad/s. El radio es $R = v_x/r \approx 15{,}2$ m, casi igual que $L/\delta = 15{,}3$ m. Este radio no depende de la velocidad.

$v_y$ y $r$ no se integran: se calculan directamente a partir de $\delta$ en cada paso. Solo $v_x$ tiene dinámica (la longitudinal de la P1). Este modelo es bueno a baja velocidad, pero no ve que el coche se abre en curva cuando la aceleración lateral crece, porque no tiene neumáticos.

### 3.3. Modelo dinámico (`pasoDinamico`)

Aplica Newton-Euler en ejes del chasis: suma de fuerzas en $x$, suma de fuerzas en $y$ y suma de momentos alrededor del CG. Las fuerzas laterales $F_{y,d}$ y $F_{y,t}$ salen del modelo de neumático (§4).

$$
\dot v_x = \frac{F_x - R_a - R_r - R_g}{m} + v_y\,r
$$

$$
\dot v_y = \frac{F_{y,d} + F_{y,t}}{m} - v_x\,r
$$

$$
\dot r = \frac{l_d\,F_{y,d} - l_t\,F_{y,t}}{I_z}
$$

Qué es cada término:

- $F_x$: fuerza longitudinal que pide el controlador, ya recortada al agarre (§4.4).
- $R_a = \tfrac12\rho\,C_d\,A_f\,v_x^2$: resistencia aerodinámica. Crece con $v_x^2$. A 10 m/s vale unos 67 N.
- $R_r = f_r\,m\,g\cos\theta\,\mathrm{sign}(v_x)$: resistencia a la rodadura, casi constante. Unos 50 N.
- $R_g = m\,g\sin\theta$: componente del peso en una pendiente. Con $\theta = 0$ vale 0.
- $v_y\,r$ y $-v_x\,r$: no son fuerzas. Aparecen porque los ejes del chasis giran con el coche y, por tanto, la velocidad cambia de dirección respecto a ellos.
- $l_d\,F_{y,d} - l_t\,F_{y,t}$: momento de guiñada. La fuerza delantera hace girar el coche hacia un lado y la trasera hacia el otro. Si se equilibran, $r$ deja de cambiar.

Ejemplo en curva estable ($\dot v_y = 0$): la ecuación lateral queda $(F_{y,d} + F_{y,t})/m = v_x\,r = a_y$. A 10 m/s en una curva de 10 m de radio, $r = 1$ rad/s y $a_y = 10$ m/s² (≈ 1 g). Los neumáticos tienen que dar entre los dos unos 2300 N.

Hipótesis que se ven en estas ecuaciones: $F_{y,d}$ se suma sin multiplicar por $\cos\delta$ (ángulos pequeños) y $F_x$ se aplica en el CG, sin repartir entre ruedas. El resto de hipótesis están en [`02_limitaciones.md`](02_limitaciones.md) §1.

## 4. Modelo de neumáticos

### 4.1. Ángulos de deriva

El angulo de deriva $\alpha$ es el angulo entre hacia dónde apunta la rueda y hacia dónde se mueve realmente la zona que está en contacto con la superficie. 

¿Por qué ocurre? --> La goma se deforma en la huella de contacto, y esa deformación es la que genera la fuerza lateral. Si no tengo $ \alpha$ no tengo Fy. 

Velocidad lateral del punto de contacto de cada eje, en ejes del vehículo:

$$
v_{y,d} = v_y + l_d\,r \qquad v_{y,t} = v_y - l_t\,r
$$

Razón por la que los signos se invierten: Pongo una regla girando sobre su centro: un extremo se mueve hacia un lado y el otro hacia el otro, esto será más rápido cuanto más lejos esté ese punto del centro. Si tengo que el coche gira a la izquierda ocurrirá: 
- El eje delantero se desplaza a la izquierda
- El eje trasero se desplaza a la derecha (signo contrario al delantero).

Todo esto se suma a la velocidad $ v_y $.

Ángulos de deriva (aproximación de ángulos pequeños, $\tan\alpha \approx \alpha$):

$$
\alpha_d = \delta - \frac{v_y + l_d\,r}{v_x}
\qquad
\alpha_t = -\,\frac{v_y - l_t\,r}{v_x}
$$

| Variable | Descripción | Unidad |
|---|---|---|
| `alpha_d` | Ángulo de deriva del eje delantero | rad |
| `alpha_t` | Ángulo de deriva del eje trasero | rad |
| `delta` | Ángulo de dirección (solo eje delantero) | rad |
| `vx_c` | Velocidad longitudinal corregida, $\max(v_x, 1)$ | m/s |

Implementación en `pasoDinamico`:

```matlab
vx_c = max(vx, 1.0); % Tomo esto para tomar como mínimo 1 y no dividir entre 0 
alpha_d = delta - (vy + p.ld*r)/vx_c;
alpha_t = - (vy - p.lt*r)/vx_c;
```


Repaso de los ángulos: 

| Ángulo | Entre... | ...y... |
|---|---|---|
| $\delta$ (dirección) | eje longitudinal del chasis | plano de la rueda delantera |
| $\beta$ (deriva del vehículo) | eje longitudinal del chasis | vector velocidad del CG, $\beta = \arctan(v_y/v_x)$ |
| $\alpha$ (deriva del neumático) | plano de la rueda | vector velocidad **del punto de contacto de esa rueda** |

### 4.2. Fuerza lateral en la zona lineal

Para que un vehículo se mueva en círculo debe haber una fuerza que lo mantenga ahí. Esta fuerza se genera en los neumáticos, que son los que están en contacto con el suelo. Estos actúan como un muelle situado en horizontal, si la rueda tiene un cierto ángulo $\alpha$ la goma se retorcerá de lado y de la misma forma esta ejercerá una fuerza en sentido contrario. 


$$
F_{y,d} = C_{\alpha d}\,\alpha_d \qquad F_{y,t} = C_{\alpha t}\,\alpha_t
$$

| Parámetro | Valor P2 | Unidad |
|---|---:|---|
| `p.Cad` | 35000 | N/rad |
| `p.Cat` | 50000 | N/rad |

$C_\alpha$ es la dureza del muelle y depende de las propiedades del neumático, en nuestro caso vale menos el delantero que el trasero. Por esta razón, el eje delantero deriva más y el vehículo describe un radio mayor al que impone la dirección. 

Fuerza que debe dar cada eje y ángulo resultante.

$$
F_{y,d} = m\,a_y\,\frac{l_t}{L} \;\Rightarrow\; \alpha_d = \frac{F_{y,d}}{C_{\alpha d}}
\qquad
F_{y,t} = m\,a_y\,\frac{l_d}{L} \;\Rightarrow\; \alpha_t = \frac{F_{y,t}}{C_{\alpha t}}
$$

El gradiente de subviraje representa cuánto volante extra necesito por cada unidad de aceleración lateral $a_y$:

$$
\delta = \frac{L}{R} + K\,a_y
\qquad
K = \frac{m}{L}\left(\frac{l_t}{C_{\alpha d}} - \frac{l_d}{C_{\alpha t}}\right)
$$

Sin deriva sería, para un radio R $ \delta = L/R $. Pero al trabajar con neumáticos reales el eje delantero deriva más que el trasero y hay que corregir $\delta$ para el mismo círculo. Esto depende proporcionalmente de la aceleración. 

Casos: 
- K > 0 vehículo subvirador. 
- K = 0 vehículo neutro. 
- K < 0 vehículo sobrevirador.

En nuestra práctica el simulador del skidpad deja $\delta$ fijo, no se añade ese giro de volante extra para compensar y como consecuencia el radio de giro se abre. Si incluimos un controlador lateral, este debería ser capaz de corregir ese error. 

### 4.3. Límites de adherencia

El muelle solo empuja hasta un máximo, a partir de ahí la goma desliza y la fuerza ya no crece.

Carga vertical por eje (estática, sin transferencia de carga):

$$
F_{z,d} = m\,g\,\frac{l_t}{L} \qquad F_{z,t} = m\,g\,\frac{l_d}{L}
$$

Saturación de la fuerza lateral:

$$
|F_{y,d}| \le \mu_d\,F_{z,d} \qquad |F_{y,t}| \le \mu_t\,F_{z,t}
$$

| Eje | $F_z$ [N] | $\mu$ | $F_{y,\max}$ [N] | $a_{y,\max}$ [g] |
|---|---:|---:|---:|---:|
| Delantero | 1128 | 1,425 | 1608 | 1,425 |
| Trasero | 1128 | 1,50 | 1692 | 1,50 |

```matlab
Fyd = max(min(Fyd, p.mu_d*Fzd), -p.mu_d*Fzd);
Fyt = max(min(Fyt, p.mu_t*Fzt), -p.mu_t*Fzt);
```

El eje que satura primero es el delantero. En el límite el coche se va de morro.

### 4.4. Fuerza longitudinal

La planta no incluye un modelo longitudinal del neumático. La fuerza $F_x$ es una entrada que se satura al agarre total:

$$
|F_x| \le F_{x,\max} = \mu_d\,F_{z,d} + \mu_t\,F_{z,t} \approx 3300\ \text{N}\ (1{,}46\,g)
$$

```matlab
Fx_max = p.mu_d*Fzd + p.mu_t*Fzt; 
Fx = max(min(Fx, Fx_max), -Fx_max);
```
En este caso estoy tomando tracción a las cuatro ruedas al tomar Fzd y Fzt.

| Límite | Valor [N] | Dónde se aplica | ¿Activo? |
|---|---:|---|---|
| Agarre total | 3300 | Planta | Solo en frenada |
| Motor `Fx_drive_max` | 2500 | Controlador | Siempre en tracción |
| Freno `Fx_brake_max` | 5000 | Controlador | No (lo recorta el agarre) |

### 4.5. Modelos de neumático más completos

> Movido a [`03_alternativas_y_eleccion.md`](03_alternativas_y_eleccion.md) §3: era la alternativa de tracción, que se descartó.

## 5. Integración numérica

`pasoDinamico` usa **Euler explícito**: calcula las derivadas con el estado actual y avanza un paso $dt$ en línea recta.

$$
z_{k+1} = z_k + f(z_k, u_k)\,dt \qquad dt = 2\ \text{ms}
$$

Es el método más simple, pero solo funciona si $dt$ es mucho menor que la dinámica más rápida del coche. En el modelo lineal la dinámica lateral más rápida a 5 m/s tiene un polo en $\lambda \approx -85$ 1/s. Euler es estable si $|1 + \lambda\,dt| < 1$:

- Con $dt = 2$ ms: $|1 - 0{,}17| = 0{,}83$ → estable.
- Con $T_s = 50$ ms: $|1 - 4{,}2| = 3{,}2$ → diverge.

Por eso el LQR de los niveles N0–N3 discretiza su modelo con Euler al mismo $dt$ que la planta, pero el N4 y el MPC, que trabajan con $T_s = 50$ ms, usan la discretización exacta $A_d = e^{A\,T_s}$ (`expm` en MATLAB).

## 6. Hipótesis y limitaciones

> Movido a [`02_limitaciones.md`](02_limitaciones.md) §1.

## 7. Conclusiones

La planta `pasoDinamico` es un modelo de bicicleta dinámico con neumático lineal que satura en $\mu F_z$, integrado con Euler a 2 ms. Reproduce bien lo que importa para seguir una trayectoria: la deriva de los neumáticos, el subviraje ($K > 0$) y un límite de agarre lateral de ≈ 1,43 g en el eje delantero, que es el que satura primero.

Al mismo tiempo es un modelo simple: carga vertical constante, sin rueda ni elipse de fricción y con las entradas aplicadas al instante. Estas hipótesis y lo que implican para las pruebas están en [`02_limitaciones.md`](02_limitaciones.md). Como la mejora de este proyecto está en el control lateral, la planta se mantiene sin cambios.

---

## Referencias

[1] Rodríguez Martínez, D. (2026). *P1. Dinámica Longitudinal del Vehículo*. Universidad de Málaga.

[2] Rodríguez Martínez, D. (2026). *P2. Dinámica Lateral del Vehículo*. Universidad de Málaga.

[3] Rodríguez Martínez, D. (2026). *P3. Diseño de controlador ACC*. Universidad de Málaga.

[4] Rodríguez Martínez, D. (2026). *P4. Seguimiento de Trayectoria*. Universidad de Málaga.

[5] Rodríguez Martínez, D. (2026). *P5. Estimación de estado y frenado de emergencia*. Universidad de Málaga.
