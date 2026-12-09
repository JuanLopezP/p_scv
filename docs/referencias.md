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
| Fang, H., Fan, R., Thuilot, B. y Martinet, P. (2006). Trajectory tracking control of farm vehicles in presence of sliding. *Robotics and Autonomous Systems*, 54(10), 828–839. https://doi.org/10.1016/j.robot.2006.04.011 *(externa)* | Deslizamiento lateral de vehículos agrícolas en el campo (03 §2.1) | Revista |
| Ospina, R. y Noguchi, N. (2020). Improved inclination correction method applied to the guidance system of agricultural vehicles. *International Journal of Agricultural and Biological Engineering*, 13(6), 183–194. *(externa)* | Error lateral del GPS por inclinación en pendiente (03 §2.1) | https://eprints.lib.hokudai.ac.jp/dspace/handle/2115/80269 |
| Li, D., et al. (2024). Applications of autonomous navigation technologies for unmanned agricultural tractors: A review. *Machines*, 12(4), 218. https://doi.org/10.3390/machines12040218 *(externa)* | Controladores de autoguiado en tractores: PP, Stanley, LQR, MPC (03 §2.1) | Acceso abierto |
| Bevly, D. M., Gerdes, J. C. y Parkinson, B. W. (2000). Yaw dynamic modeling for improved high speed control of a farm tractor. *ASME IMECE, Dynamic Systems and Control*, vol. 1, 551–557. https://doi.org/10.1115/IMECE2000-2347 *(externa)* | LQR en tractor y efecto de la dinámica de guiñada (03 §2.1) | ASME |
| Pearson, P. (2007). *Modeling and Validation of Hitched Loading Effects on Tractor Yaw Dynamics* [Tesis]. Auburn University. *(externa)* | Efecto del apero enganchado en la guiñada del tractor (03 §2.1) | https://etd.auburn.edu/handle/10415/819 |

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
