# Gaming

<div align="center">
    <img width=100px src="https://img.shields.io/badge/lenguage-%20c++-blue" alt="c++">
    <img width=100px src="https://img.shields.io/badge/status-in%20process-orange" alt="In process">
</div>

## Objetivo

Proyeccion de incentivo para el paciente en forma de huellas sobre el suelo

---

## Topics

**Suscribed:**

- `/frame_state` (nimble_interfaces/msg/FrameState)
  - **Origen:** cables_robot
  - Posición y velocidad en x del marco, información del sensor óptico

- `/step_target` (nimble_interfaces/msg/TherapyRequirements)
  - **Origen:** states_machine
  - Altura y longitud de paso buscada 

**Publishes:**

*NONE*

---

## Lanzar el gaming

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
