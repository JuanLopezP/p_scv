# 02. Limitaciones de la planta base

> La planta está descrita en [`01_analisis_planta.md`](01_analisis_planta.md). Aquí se recogen sus hipótesis y lo que, por ellas, no puede reproducir.

## 1. Hipótesis y limitaciones

Una hipótesis es algo que se supone a propósito para simplificar el modelo. Por ejemplo, que la carga sobre cada eje no cambia. Una limitación es lo que el modelo no puede reproducir por culpa de esa hipótesis. Con la carga constante, el coche no gana agarre delante al frenar.
 
### 1.1. Hipótesis del modelo de bicicleta
 
| Hipótesis | Qué supone | ¿La respeta `pasoDinamico`? | Consecuencia |
|---|---|---|---|
| Una sola vía | Las dos ruedas de cada eje se agrupan en una | Sí: solo `Fyd` y `Fyt`, una por eje | Sin reparto izquierda/derecha ni transferencia lateral |
| Movimiento plano | Sin cabeceo, balanceo ni transferencia de carga | Sí: `Fzd` y `Fzt` constantes | La carga no cambia al acelerar, frenar o girar |
| Ángulos pequeños | $\tan\alpha \approx \alpha$ | Sí: α sin `atan` | Error con α grandes (derrape) |
| Régimen estacionario | $v_x$ constante, radio ≫ batalla | **No**: integra $v_x$ con acoplamiento $v_y r$ | Más general que el modelo lineal de la diap. 28 |
 
 
### 1.2. Limitaciones del neumático y de las fuerzas
 
| Limitación | Dónde se ve en el código | Efecto |
|---|---|---|
| Sin dinámica de rueda ni deslizamiento $\sigma$ | `Fx` entra directo al chasis | Tracción ideal e instantánea. Un TCS no tiene variable que regular |
| Sin elipse de fricción | `Fx` y `Fy` se saturan por separado | Sobrestima la aceleración en curva |
| Neumático lineal con saturación dura | `Fy = C·α` recortada con `min`/`max` | Sin pico ni caída tras el pico |
| $C_\alpha$ y $\mu$ constantes | Parámetros fijos en `p` | Sin efecto de carga, presión ni temperatura |
| $F_{x,\max}$ suma ambos ejes | `Fx_max = mu_d*Fzd + mu_t*Fzt` | Tracción total implícita. El agarre nunca limita en tracción |
 
 
### 1.3. Limitaciones de la dinámica del vehículo
 
| Limitación | Efecto |
|---|---|
| $F_x$ aplicada en el CG | Sin momento de guiñada por reparto de par: no permite torque vectoring |
| Sin carga aerodinámica (no hay $C_L$) | El agarre no crece con la velocidad |
| Motor de fuerza constante sin límite de potencia | 2500 N a 36 m/s son 90 kW (reglamento FS: 80 kW, fuente externa por comprobar) |
| Sin dinámica de actuadores ni límite de $\delta$ | Las entradas se aplican de forma instantánea y sin tope |
 
### 1.4. Limitaciones numéricas
 
| Aspecto | Código | Efecto |
|---|---|---|
| Euler explícito, $dt = 0{,}002$ s | `x_next = x + dx*dt` | Suficiente con 2 ms (ver `01` §5), pero puede no serlo con una rueda (dinámica rápida) |
| Velocidad corregida | `vx_c = max(vx, 1)` | α erróneo (menor que el real) por debajo de 1 m/s |
| Sin marcha atrás | `vx_next = max(..., 0)` | No modela vx < 0 |
| Rodadura con `sign(vx)` | `sign(0) = 0` | Sin resistencia de rodadura en el arranque |
 
### 1.5. Riesgos de integración

La mejora no modifica `pasoDinamico`: mantiene su interfaz, sus 6 estados y los parámetros de `p`. El único riesgo está fuera de la planta: los límites del motor y del freno se aplican en el controlador de velocidad, así que con otro controlador la planta acepta hasta 3300 N.

## 2. Limitaciones que importan para las pruebas

| Limitación | Prueba afectada | Consecuencia |
|---|---|---|
| Agarre lateral limitado a $\mu F_z$ (≈ 1,43 g en el eje delantero) | E3 (horquilla, $R \approx 4{,}9$ m) | Por encima de $v = \sqrt{\mu g R} \approx 8{,}3$ m/s ningún controlador mantiene la trayectoria. Un mejor control no crea agarre |
| Deriva que crece con $a_y$ (subviraje, $K > 0$) | E2 (skidpad) y E3 | Con $\delta$ fijo el radio se abre. Pure Pursuit y Stanley no la modelan y dejan un error en curva que crece con la velocidad |
| $\delta$ sin tope ni dinámica de actuador | E3 y E5 | La planta acepta cualquier $\delta$ al instante. Un controlador puede pedir giros imposibles (Stanley vibraba con picos de $\dot\delta$ de 33 rad/s), por eso el tope $\delta_{max} = 0{,}5$ rad se pone en el controlador |
| Carga vertical constante | E3 | El límite de agarre es el mismo al frenar, acelerar o girar. Los 8,3 m/s de la horquilla no dependen de cómo se entre en la curva |
