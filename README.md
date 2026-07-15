# Nimble

<!--Añadir imagen del logo-->

<div align="center">
<img width=100px src="https://img.shields.io/badge/status-in%20process-orange" alt="In process"></a>

<!-- <img width=100px src="https://img.shields.io/badge/license-Apache-green" alt="explode"></a> -->
</div>

## Índice

1. [Instalación del paquete](#instalación-del-paquete)

2. [Anotaciones](#anotaciones)

3. [Nodos](#nodos)
   * [HMI](https://github.com/BeSTURJC/nimble_release/tree/master/nimble/src/docs/hmi.md)
   * [Kinematic Model](https://github.com/BeSTURJC/nimble_release/tree/master/nimble/src/docs/kinematic_model.md)
   * [Gait Control](https://github.com/BeSTURJC/nimble_release/tree/master/nimble/src/docs/gait_control.md)
   * [Control MSD](https://github.com/BeSTURJC/nimble_release/tree/master/nimble/src/docs/Control_MSD.md)
   * [Control ZMP](https://github.com/BeSTURJC/nimble_release/tree/master/nimble/src/docs/Control_ZMP.md)
   * [Frame](https://github.com/BeSTURJC/nimble_release/tree/master/nimble/src/docs/frame.md)
   * [Gaming](https://github.com/BeSTURJC/nimble_release/tree/master/nimble/src/docs/gaming.md)
   * [States Machine](https://github.com/BeSTURJC/nimble_release/tree/master/nimble/src/docs/states_machine.md)
   * [Simulink Node](https://github.com/BeSTURJC/nimble_release/tree/master/nimble/src/docs/simulink_node.md)

4. [Tipos de Mensaje Utilizados](#tipos-de-mensaje-utilizados)

5. [Equipo](#equipo)

---
---

## Instalación y ejecución

0. **Requisitos sistema:**

* Ubuntu 22.04
* Instalación desktop de ROS2 Humble

1. **Crear una carpeta workspace** 
Normalmente desde un terminal situado en la carpeta home/ de nuestro sistema copiar el repositorio ejecutando:
```bash
git clone https://github.com/BeSTURJC/nimble_release.git
```
Se recomienda modificar el nombre de la carpeta creada a "nimble_ws".

3. **Compilar:** Situarse en "cd nimble_ws/nimble" y ejecutar "colcon build". Rezar a vuestra divinidad favorita.
                 Situarse en "cd nimble_ws/uros_ws" y ejecutar "colcon build". Rezar a vuestra divinidad favorita.
                 Situarse en "cd nimble_ws/uros" y ejecutar "colcon build". Rezar a vuestra divinidad favorita.  
              
5. **Cargar la instalaciones** con "source nimble_ws/nimble/install/setup.bash " /  "source nimble_ws/uros/install/setup.bash " / "source nimble_ws/uros_ws/install/setup.bash "

* Este paso hay que realizarlo cada vez que se abre un nuevo terminal. Para evitarlo, abrir un terminal nuevo, ejecutar "sudo gedit .bashrc"
          Se abrirá un archivo en el que debemos copiar al final la siguiente instrucción:

   ```bash
   source ~/nimble_ws/nimble/install/setup.bash
   source ~/nimble_ws/uros/install/setup.bash
   source ~/nimble_ws/uros/uros_ws/install/setup.bash
   ```

   De esta forma se ejecuta automáticamente al abrir un nuevo terminal. De todas formas, al compilar algo nuevo habrá que reiniciar el terminal para que se
          actualice ese archivo.

5. **Ejecución del sistema**

*EXO-H3*
- Encender el ExoH3.
- Conectar el Peak-CAN y activar puertos. En un terminal:
```bash
sudo ip link set can0 type can bitrate 1000000
sudo ip link set can0 up
```
- Arrancar Matlab y ejecutar el modelo Simulink en /nimble_ws/Simulink_H3/ROS_Online/H3_NodeROS.slx
  NO HACERLO SIN HABER ABIERTO LOS PUERTOS PARA PEAK-CAN O HABRÄ QUE RECONFIGURAR EL MODELO
- En el caso del mainPC existe un fichero launch para ejecutar todos los nodos en una única instrucción. Ejecutar:
```bash
ros2 launch nimble nimble_launch.py
```

*HMI*

- Arrancar HMI web en la dirección  http://127.0.0.1:5000. Enviar velocidad,step length y numero de ciclos. Pulsar START y después WALK.

*ST-MARCO*

- Resetear o flashear ST
- En un terminal nuevo ejecutar para abrir el puerto serie:
```bash
    ros2 run micro_ros_agent micro_ros_agent serial -b 115200 --dev /dev/ttyACM0
```
- Si se quiere poder controlar el marco manualmente.En un terminal nuevo ejecutar:
```bash
ros2 run nimble control_ZMP
```
    comandos control: VELOCITY
              Vxx
              POSITION
              Pyy
              SENSORVE seguir sensor optico
              SENSORP0

---

6. **Lanzar el gaming**

KRIA 260 (FPGA)
- Encender la FPGA, si inicia correctamente, en la base del ventilador deben haber 2 leds encendidos, y uno en el medio que parpadea.
- Conectar el cable ethernet del Main PC al puerto de abajo a la derecha de la kria, es el que tiene puesta la IP fija 192.168.1.10.
- Conectar el cable VGA y el módulo **PMOD** a la kria. Ocupa los pines de **PMOD1 y PMOD2** de la placa.

Para accedeer a la kria, abrir un terminal y conectarse por SSH. Debemos tener configurada una IP fija también en nuestro puerto de red, dentro del mismo rango de la otra: 192.168.1.xxx (no se puede repetir el 10). En el main PC esto ya está configurado, no hace falta repetirlo.

**Usuario:** `ubuntu`  
**Contraseña:** `kria260tfg`

- Acceder por **SSH**
```bash
ssh ubuntu@192.168.1.10
```

Para lanzar el script de ROS hay que hacerlo como root:

- Iniciar sesión como root y poner la contraseña:
```bash
sudo -i
```

- Lanzar el script de ROS:
```bash
ros2 run nimble gaming.py
```

Eso es todo, se debería ver la pisada.

**¡¡¡IMPORTANTE!!!!** La Kria es un mini ordenador, apagar correctamente antes de quitar la fuente de alimentación.
```bash
sudo shutdown -h now
```

Cuando se apaguen todos los leds, ya se puede desconectar. El **ventilador siempre está funcionando**.

**ERRORES FRECUENTES**

- Si se cuelga la pisada, o se lanza de nuevo una nueva separación de pisada, puede fallar a veces:
*Se recomienda terminar el proceso de ROS y lanzarlo nuevamente.*


- Si al encender la Kria, no parpadean correctamente la secuencia de leds que se encuentran en la base del ventilador, o el SSH no responde:
*Se recomienda resetear desde el pulsador que se encuentra al lado de una fila de 6 LEDs, y si aún así no responde, entonces desconectar y volver a conectar la fuente de alimentación de la Kria (No, no trae interruptor de encendido).*

- Si el Sistema Operativo no inicia, o persisten los fallos: *verificar que la tarjeta SD se encuentre bien colocada (parte de abajo de la placa). También se puede conectar una pantalla con display port, teclado y ratón para ver el terminal y revisar que puede estar fallando.*

---

## Anotaciones

* Existen 2 paquetes diferentes e imprescindibles:

  * nimble_interfaces: Contiene el servicio para la generacion de trayectorias ideales (NN) y los mensajes creados para almacenar información  de forma concreta (para el resto se usan msgs predefinidos en ROS2). Al final del documento hay una lista de los tipos de mensaje creados y los distintos campos que contienen

  * nimble: Incluye todos los nodos a ejecutar tanto en el mainPC como el los diferentes micros o raspberrys.

Cada nodo está suscrito a todos los topics indicados y preparado para publicar lo necesario (o eso creo).

Tiene las funciones asociadas a la recepción de cada mensaje (callbacks). En esos callbacks se almacena cada mensaje en una estructura de datos para procesarlos según el objetivo de cada nodo. La estructura está pensada para almacenar los mensajes según lleguen y poder hacer el procesamiento necesario según el nodo. De esta manera se puede comprobar si ya llegó toda la información, subdividirlo en varias funciones de procesamiento si solo se necesitan 2 mensajes, directamente en el callback si solo hace falta un mensaje...según cada nodo.

Además cada nodo tiene un timer (de perido ajustable, default:1000ms) que ejecuta un callback por si se quiere publicar o ejecutar algo periódicamente. Típicamente los sensores se publican cada cierto tiempo, habrá casos en los que solo se quiera publicar si ocurre algo concreto, por ejemplo para enviar un set point. En caso de no usarlo eliminadlo para evitar que entre innecesariamente.

Ahora que cada cual haga sus chapuzas correspondientes en cada nodo. Salud y república. Deslicen hacia abajo para más info interesante, suscribanse y denle a like.

---
---

## TIPOS DE MENSAJE UTILIZADOS

### Mensajes y servicios custom y los campos que contienen

#### nimble_interfaces/msg/Measurements

- `std_msgs/Header header`
* `float64 height`
* `float64 femur`
* `float64 tibia`
* `float64 height_ankle`
* `float64 distance_to_heel`
* `float64 distance_to_toe`
* `float64 depth_pelvis`
* `float64 width_pelvis`

#### nimble_interfaces/msg/TherapyRequirements

- `std_msgs/Header header`
* `float64 speed`
* `float64 step_length`
* `float64 step_height`
* `int32 min_assist`
* `int32 max_assist`

#### nimble_interfaces/msg/FrameState

- `std_msgs/Header header`
* `float64 optic_sensor`
* `float64 velocity`
* `float64 position`

#### nimble_interfaces/msg/JointsTrajectory (tanto para trayectoria completa como punto a punto)
- `std_msgs/Header header`
-  std_msgs/Float32MultiArray phase (fase de marcha)
-  trajectory_msgs/msg/JointTrajectory trajectory
-  bool new_indicator (indicador de que la trayectoria completa es nueva)

#### nimble_interfaces/msg/CartesianTrajectory (tanto para trayectoria completa como punto a punto)

- `std_msgs/Header header`
* `geometry_msgs/Point[] left_pelvis`
  * `float64 x`
  * `float64 y`
  * `float64 z`
* `geometry_msgs/Point[] right_pelvis`
* `geometry_msgs/Point[] base_pelvis`
* `geometry_msgs/Point[] left_hip`
* `geometry_msgs/Point[] right_hip`
* `geometry_msgs/Point[] left_knee`
* `geometry_msgs/Point[] right_knee`
* `geometry_msgs/Point[] left_ankle`
* `geometry_msgs/Point[] right_ankle`
* `geometry_msgs/Point[] left_heel`
* `geometry_msgs/Point[] right_heel`
* `geometry_msgs/Point[] left_toe`
* `geometry_msgs/Point[] right_toe`

#### nimble_interfaces/srv/TrajGeneratorService (a partir de medidas y necesidades de paso genera la trayectoria ideal articulaciones)

- Request 1: `measurements` (nimble_interfaces/msg/Measurements)
* Request 2: `therapy_requirements` (nimble_interfaces/msg/TherapyRequirements)
* Response: `joints_trajectory` (trajectory_msgs/msg/JointTrajectory)

#### nimble_interfaces/srv/CartesianTrajService (a partir de trayectoria articular completa calcula la cartesiana completa y los parametros de paso resultantes)

- Request 1: `measurements` (nimble_interfaces/msg/Measurements)
* Request 2: `joints_trajectory` (trajectory_msgs/msg/JointTrajectory)
* Response 1: `cartesian_trajectory` (nimble_interfaces/msg/CartesianTrajectory)
* Response 2: `step_target` (nimble_interfaces/msg/TherapyRequirements)

---
---

## Mensajes utilizados de los predefinidos en ROS

### sensor_msgs/msg/JointState

- `std_msgs/Header header`
* `string[] name` (seguiremos este orden para articulaciones ["hipR", "kneeR", "ankleR","hipL", "kneeL", "ankleL"]) ó ["x","y","z"] si es cartesiana
* `float64[] position` (vector de vectores con posicion angular)
* `float64[] velocity` (análogo al anterior con velocidades)
* `float64[] effort` (análogo al anterior con velocidades)

### geometry_msgs/Point
  * `float64 x`
  * `float64 y`
  * `float64 z`

### trajectory_msgs/msg/JointTrajectory

- `std_msgs/Header header`
* `string[] joint_names` (seguiremos este orden ["hipR", "kneeR", "ankleR","hipL", "kneeL", "ankleL","pelvisList", "pelvisTilt", "hipR_Abd", "hipL_Abd"])
* `JointTrajectoryPoint[] points`
  * `float64[] positions`
  * `float64[] velocities`
  * `float64[] accelerations`
  * `float64[] effort`
  * `duration time_from_start`

### std_msgs/Int32MultiArray

- `MultiArrayLayout layout`
* `int32[] data`

### std_msgs/Float32MultiArray

- `MultiArrayLayout layout`
* `float32[] data`

### std_msgs/Int16

- `int16 data`

 ---
 ---

## Equipo

* [Juan Carballeira](https://github.com/jcarballeira)
* [Jaime Ramos](https://github.com/jaimeramosr)
* [Adrián Madinabeitia](https://github.com/Adrimapo)
  
