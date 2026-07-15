# Control MSD

<div align="center">
    <img width=100px src="https://img.shields.io/badge/lenguage-%20c++-blue" alt="c++">
    <img width=100px src="https://img.shields.io/badge/status-in%20process-orange" alt="In process">
</div>

## Objetivo

Control MSD de las articulaciones del Exo H3. Por ahora no está implementado el control publica jointsSP directamente con lo que le llega de joints_target.


---

## Topics

**Suscribed:**

- `/joints_target` (nimble_interfaces/msg/JointsTrajectory)
  - **Origen:** gait_control
  - Objetivo actual ideal de las articulaciones según fase de marcha

- `/joints_state` (sensor_msgs/msg/JointState)
  - **Origen:** Nodo_Simulink (H3)
  - Información actual de las articulaciones del H3

- `/assistLevel` (std_msgs/Int32MultiArray)
  - **Origen:** states_machine
  - Vector nivel de asistencia para articulaciones

- `/interactionTorque` (std_msgs/Float32MultiArray)
  - **Origen:** Nodo_Simulink (H3)
  - Torque de interacción medido por el H3, 6 elementos ["hipR", "kneeR", "ankleR","hipL", "kneeL", "ankleL"]

- `/FSR` (std_msgs/ByteMultiArray)
  - **Origen:** Nodo_Simulink (H3)
  - Contacto con el suelo, 4 elementos [heelR, toeR, heelL, toeL] 

**Publishes:**

- `/jointsSP` (sensor_msgs/msg/JointState)
  - Set points enviados al Exo (posición, velocidad o torque)
