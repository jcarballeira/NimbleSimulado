# Gait Control

<div align="center">
    <img width=100px src="https://img.shields.io/badge/lenguage-%20c++-blue" alt="c++">
    <img width=100px src="https://img.shields.io/badge/status-in%20process-orange" alt="In process">
</div>

## Objetivo

Publicación a frecuencia concreta marcada por el tiempo de muestreo de targets actuales tanto articulares para el exo como cartesianos pelvis: para marco (x) y cables(y,z,pelvisList).

---

## Topics

**Suscribed:**

- `/joints_trajectory` (nimble_interfaces/msg/JointsTrajectory)
  - **Origen:** states_machine
  - Trayectoria articular ideal para paso completo. El numero de puntos depende de la frecuancia de publicacion de setpoints.
  
- `/cartesian_trajectory` (nimble_interfaces/msg/CartesianTrajectory)
  - **Origen:** states_machine
  - Trayectoria cartesiana ideal para paso completo (pelvis, toe, heel, ankle). El numero de puntos depende de la frecuancia de publicacion de setpoints.  
  
- `/therapy_requirements` (nimble_interfaces/msg/TherapyRequirements)
  - **Origen:** hmi
  - objetivo dist y altura de paso, rangos de asistencia,velocidad...  

- `/joints_state` (sensor_msgs/msg/JointsState)
  - **Origen:** ExoH3 (Simulink)
  - Estado actual articulaciones (hipR,kneeR,ankleR,hipL,kneeL,ankleL)
  -   
**Publishes:**

- `/pelvissP` (sensor_msgs/msg/JointState)
  - Objetivo actual de robot cables (delta y, delta z, pelvisList) [m.m.rad]
    
- `/joints_target` (nimble_interfaces/msg/JointsTrajectory)
  - objetivo actual del control MSD (joints_trajectory punto por punto con %marcha asociado)
    
- `/cartesian_target` (nimble_interfaces/msg/CartesianTrajectory)
  - Objetivo cartesiano actual de todas las articulaciones
 
- `/SpeedReference`(std_msgs/msg/Float32)
  - set point de velocidad de avance X del marco
 
- `/ControlMode` (std_msgs/msg/Float32)
  - Modo de control marco : 1 posicion, 2 velocidad, 4 sensor óptico
