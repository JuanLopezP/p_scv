# Referencias del proyecto

Reunidas de la diapositiva 7 de `evaluacion_intermedia_juan_lopez.pptx`, de las secciones "Fuentes" de `docs/anexos/B_apuntes_estudio.md` y de los hilos del proyecto.
Las marcadas con *(externa)* no forman parte del material de la asignatura.
Las marcadas con *(comprobar)* las he citado de memoria: verifica autores, año y enlace antes de usarlas.

## 1. Material de la asignatura (prioridad)

- Rodríguez Martínez, D. (2026). *P1. Dinámica Longitudinal del Vehículo*. Universidad de Málaga.
- Rodríguez Martínez, D. (2026). *P2. Dinámica Lateral del Vehículo*. Universidad de Málaga.
- Rodríguez Martínez, D. (2026). *P3. Control ACC*. Universidad de Málaga.
- Rodríguez Martínez, D. (2026). *P4. Seguimiento de Trayectoria*. Universidad de Málaga.
- Rodríguez Martínez, D. (2026). *P5. Estimación de Estado*. Universidad de Málaga.
- Temario SCV, UMA (2026/27): Tema 2.2 *Neumáticos y dinámica lateral*; Tema 3.3 *Introducción al MPC* (diap. 12–15 y 21).

## 2. Artículos y libros

| Referencia | Para qué | Dónde |
|---|---|---|
| Coulter, R. C. (1992). *Implementation of the Pure Pursuit Path Tracking Algorithm* (CMU-RI-TR-92-01). Carnegie Mellon University. | Pure Pursuit (citado en la P4) | Web CMU |
| Thrun, S., et al. (2006). Stanley: The robot that won the DARPA Grand Challenge. *Journal of Field Robotics*, 23(9), 661–692. | Ley de Stanley, §9.2, ec. 7–9 | Repo: `temario_practicas/T1-Vhsistctrol/lecturas_complementarias/thrun.stanley05.pdf` |
| Hoffmann, G. M., Tomlin, C. J., Montemerlo, M. y Thrun, S. (2007). Autonomous automobile trajectory tracking for off-road driving: Controller design, experimental validation and racing. *American Control Conference*. *(externa)* | Análisis y ajuste de Stanley | https://ai.stanford.edu/~gabeh/papers/hoffmann_stanley_control07.pdf |
| Snider, J. M. (2009). *Automatic Steering Methods for Autonomous Automobile Path Tracking* (CMU-RI-TR-09-08). Carnegie Mellon University. *(externa, comprobar)* | Comparación PP / Stanley / otros en simulación | Web CMU |
| Rajamani, R. (2012). *Vehicle Dynamics and Control* (2.ª ed.). Springer. *(externa)* | Modelo de bicicleta en errores y LQR (cap. 2–3) | Biblioteca |
| Borrelli, F., Bemporad, A. y Morari, M. (2017). *Predictive Control for Linear and Hybrid Systems*. Cambridge University Press. *(externa)* | Teoría de MPC | Biblioteca / web de los autores |
| Kabzan, J., et al. (2020). AMZ Driverless: The full autonomous racing system. *Journal of Field Robotics*. *(externa)* | MPC en Formula Student Driverless | Revista / arXiv |
| Liniger, A., Domahidi, A. y Morari, M. (2015). Optimization-based autonomous racing of 1:43 scale RC cars. *Optimal Control Applications and Methods*. *(externa)* | MPC para carreras | Revista / arXiv |

## 3. Recursos en línea (para aprender, no como fuente primaria)

- MathWorks. (s. f.). *Understanding Model Predictive Control* [Serie de vídeos]. https://es.mathworks.com/videos/series/understanding-model-predictive-control.html
- MathWorks. (s. f.). *Pure Pursuit Controller*. Documentación de Robotics System Toolbox. https://es.mathworks.com/help/robotics/ug/pure-pursuit-controller.html
- Theers, M. y Singh, M. (s. f.). Pure Pursuit. En *Algorithms for Automated Driving*. https://thomasfermi.github.io/Algorithms-for-Automated-Driving/Control/PurePursuit.html
- Ding, Y. (s. f.). *Three Methods of Vehicle Lateral Control: Pure Pursuit, Stanley and MPC*. Medium. https://dingyan89.medium.com/three-methods-of-vehicle-lateral-control-pure-pursuit-stanley-and-mpc-db8cc1d32081 *(comprobar autor y fecha)*
- Atharva-05. (2022). *stanley_control* [Repositorio de GitHub, Python/ROS]. https://github.com/Atharva-05/stanley_control
- MathWorks. (s. f.). *Vehicle Path Tracking Using Stanley Controller* [Repositorio de GitHub, Simulink; requiere Automated Driving Toolbox y Vehicle Dynamics Blockset]. https://github.com/mathworks/vehicle-stanley-controller
- Yano, S. (s. f.). Stanley. En *Autonomous Vehicle Control Beginners Guide*. https://shisatoyano.github.io/AutonomousVehicleControlBeginnersGuide/path_tracking/stanley.html *(comprobar autor y fecha)*
- Brunton, S. *Control Bootcamp* (YouTube): vídeo de LQR y vídeo de MPC.
- University of Toronto. *Introduction to Self-Driving Cars* (Coursera), módulo 6 *Vehicle Lateral Control*: Pure Pursuit, Stanley y MPC. https://www.coursera.org/learn/intro-self-driving-cars
