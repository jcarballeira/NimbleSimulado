# Kinematic model

<div align="center">
    <img width=100px src="https://img.shields.io/badge/lenguage-%20c++-blue" alt="Python">
    <img width=100px src="https://img.shields.io/badge/status-in%20process-orange" alt="In process">
</div>

## Objetivo

Paso de espacio articular a cartesiano del Exo, obteniendo posiciones xyz del maleolo y la pelvis, a partir de la posicion medida de las articulaciones del exo + setpoint de la pelvis (no hay sensor cables)

---

## Topics

**Suscribed:**

- `/joints_state` (sensor_msgs/msg/JointState)
  - **Origen:** Nodo_Simulink (H3)
  - Información actual de las articulaciones del H3

- `/pelvisSP` (sensor_msgs/msg/JointState)
  - **Origen:** gait control
  - comando para el robot por cables [y,z, pelvis List] (m, m, rad)

- `/measurements` (nimble_interfaces/msg/Measurements)
  - **Origen:** hmi
  - Medidas físicas del paciente

**Publishes:**

- `/cartesian_state` (nimble_interfaces/msg/CartesianTrajectory)
  - Posiciones xyz acumuladas hasta el instante actual tanto de la pelvis como del maleolo

