# Referencias del proyecto

Fuentes citadas en la documentación del proyecto. Las marcadas con *(externa)* no forman parte del material de la asignatura.

## 1. Material de la asignatura (prioridad)

- Rodríguez Martínez, D. (2026). *P1. Dinámica Longitudinal del Vehículo*. Universidad de Málaga.
- Rodríguez Martínez, D. (2026). *P2. Dinámica Lateral del Vehículo*. Universidad de Málaga.
- Rodríguez Martínez, D. (2026). *P3. Diseño de controlador ACC*. Universidad de Málaga.
- Rodríguez Martínez, D. (2026). *P4. Seguimiento de Trayectoria*. Universidad de Málaga.
- Rodríguez Martínez, D. (2026). *P5. Estimación de estado y frenado de emergencia*. Universidad de Málaga.
- Temario SCV, UMA (2026/27).

## 2. Artículos y libros

| Referencia | Para qué | Dónde |
|---|---|---|
| Coulter, R. C. (1992). *Implementation of the Pure Pursuit Path Tracking Algorithm* (CMU-RI-TR-92-01). Carnegie Mellon University. | Pure Pursuit (citado en la P4) | Web CMU |
| Thrun, S., et al. (2006). Stanley: The robot that won the DARPA Grand Challenge. *Journal of Field Robotics*, 23(9), 661–692. | Ley de Stanley, §9.2, ec. 7–9 | Lecturas complementarias del Tema 1 (material de la asignatura) |
| Hoffmann, G. M., Tomlin, C. J., Montemerlo, M. y Thrun, S. (2007). Autonomous automobile trajectory tracking for off-road driving: Controller design, experimental validation and racing. *American Control Conference*. *(externa)* | Análisis y ajuste de Stanley | https://ai.stanford.edu/~gabeh/papers/hoffmann_stanley_control07.pdf |
| Rajamani, R. (2012). *Vehicle Dynamics and Control* (2.ª ed.). Springer. *(externa)* | Modelo de bicicleta en errores y LQR (cap. 2–3) | Biblioteca |
| Borrelli, F., Bemporad, A. y Morari, M. (2017). *Predictive Control for Linear and Hybrid Systems*. Cambridge University Press. *(externa)* | Teoría de MPC | Biblioteca / web de los autores |
| Fang, H., Fan, R., Thuilot, B. y Martinet, P. (2006). Trajectory tracking control of farm vehicles in presence of sliding. *Robotics and Autonomous Systems*, 54(10), 828–839. https://doi.org/10.1016/j.robot.2006.04.011 *(externa)* | Deslizamiento lateral de vehículos agrícolas en el campo (03 §2) | Revista |
| Li, D., et al. (2024). Applications of autonomous navigation technologies for unmanned agricultural tractors: A review. *Machines*, 12(4), 218. https://doi.org/10.3390/machines12040218 *(externa)* | Controladores de autoguiado en tractores: PP, Stanley, LQR, MPC (03 §2) | Acceso abierto |
| Ding, Y. *Three Methods of Vehicle Lateral Control: Pure Pursuit, Stanley and MPC*. Medium. *(externa, divulgativa)* | Introducción a PP, Stanley y MPC (04a) | Web |
| Pearson, P. (2007). *Modeling and Validation of Hitched Loading Effects on Tractor Yaw Dynamics* [Tesis]. Auburn University. *(externa)* | Efecto del apero enganchado en la guiñada del tractor (03 §2) | https://etd.auburn.edu/handle/10415/819 |

## 3. Recursos en línea (para aprender, no como fuente primaria)

- MathWorks. (s. f.). *Understanding Model Predictive Control* [Serie de vídeos]. https://es.mathworks.com/videos/series/understanding-model-predictive-control.html
- MathWorks. (s. f.). *Pure Pursuit Controller*. Documentación de Robotics System Toolbox. https://es.mathworks.com/help/robotics/ug/pure-pursuit-controller.html
- Theers, M. y Singh, M. (s. f.). Pure Pursuit. En *Algorithms for Automated Driving*. https://thomasfermi.github.io/Algorithms-for-Automated-Driving/Control/PurePursuit.html
- Atharva-05. (2022). *stanley_control* [Repositorio de GitHub, Python/ROS]. https://github.com/Atharva-05/stanley_control
- MathWorks. (s. f.). *Vehicle Path Tracking Using Stanley Controller* [Repositorio de GitHub, Simulink; requiere Automated Driving Toolbox y Vehicle Dynamics Blockset]. https://github.com/mathworks/vehicle-stanley-controller
- Brunton, S. *Control Bootcamp* (YouTube): vídeo de LQR y vídeo de MPC.

## 4. Uso de herramientas de inteligencia artificial

Durante el proyecto he utilizado herramientas de IA generativa como apoyo:

- **Claude (Anthropic)**, como tutor técnico y asistente: explicación de conceptos
  (LQR, MPC, EKF), revisión y corrección de la documentación, apoyo en la
  escritura y depuración del código MATLAB, y preparación de la presentación.
- **Gemini (Google)**, para buscar referencias e información en línea y para
  contrastar información.
- **ChatGPT (OpenAI)**, para obtener información y entender los conceptos.

Las decisiones de diseño, la ejecución de las simulaciones y la interpretación
de los resultados son mías. Todos los resultados que aparecen en el repositorio
salen de los scripts incluidos y se pueden reproducir.

- Anthropic. (2026). *Claude* [Modelo de lenguaje de gran tamaño]. https://claude.ai
- Google. (2026). *Gemini* [Modelo de lenguaje de gran tamaño]. https://gemini.google.com
- OpenAI. (2026). *ChatGPT* [Modelo de lenguaje de gran tamaño]. https://chatgpt.com
