#!/bin/bash

LOG="$HOME/nimble_ws/nimble/general_log.txt"
echo "==============================" >> "$LOG"
echo "INICIO: $(date)" >> "$LOG"

# ================================
# Cargar entorno ROS2
# ================================
source /opt/ros/humble/setup.bash
export ROS_DOMAIN_ID=0
source ~/nimble_ws/nimble/install/setup.bash
source ~/Desktop/nimble_ws/nimble/install/setup.bash
source ~/Desktop/nimble_ws_MSD/install/setup.bash
source ~/nimble_ws/uros/install/setup.bash
source ~/nimble_ws/uros/uros_ws/install/setup.bash
export PATH=$PATH:/home/jaime/.local/bin
export PYTHONPATH=$PYTHONPATH:/home/jaime/nimble_ws/nimble/src/nimble/src

# ================================
# Ventana de información previa al lanzamiento
# ================================
zenity --question \
    --title="Instrucciones Previas - Nimble" \
    --text="Bienvenido al sistema Nimble. 
    
Comprobaciones previas:
- El interruptor general del sistema está encendido y ambas setas de emergencia desactivadas.
- El Exo H3 está encendido y con ambos indicadores luminosos en verde.
- El conector USB para la comunicación está conectado.

Si todo es correcto pulse OK. En caso contrario pulse CANCEL y una vez listo reinicie el sistema." \
    --ok-label="OK" \
    --cancel-label="CANCELAR"

# Capturamos el código de salida de Zenity
ZENITY_EXIT_CODE=$?

if [ $ZENITY_EXIT_CODE -eq 1 ] || [ $ZENITY_EXIT_CODE -eq 5 ]; then
    # Usuario pulsó CANCEL o cerró la ventana → salir del script
    echo "Ejecución cancelada por el usuario antes de iniciar ROS2." >> "$LOG"
    exit 0
fi

# # Prepare CAN comunicaion with EXOSKELETON
# sudo ip link set can0 type can bitrate 1000000
# sudo ip link set can0 up

# # Prepare CAN comunication with Cable ROBOT
# sudo ip link set can1 type can bitrate 1000000
# sudo ip link set can1 up

# # setsid ros2 run micro_ros_agent micro_ros_agent serial -b 115200 --dev /dev/ttyACM0 >>"$LOG" 2>&1 &
# # MICRO_ROS_PID=$!
# #ros2 run micro_ros_agent micro_ros_agent serial -b 115200 --dev /dev/ttyACM0

# # Lanzar micro_ros_agent en script separado
# setsid ~/nimble_ws/nimble/microros_agent.sh
# MICRO_ROS_PID=$(cat /tmp/micro_ros_pid.txt)

# zenity --question \
#     --title="Conexión del Marco Ambulatorio" \
#     --text="Por favor, pulse el botón de arranque del controlador para el marco móvil." \
#     --ok-label="DONE" \
#     --cancel-label=""

# # Capturamos el código de salida de Zenity
# ZENITY_EXIT_CODE=$?

# if [ $ZENITY_EXIT_CODE -eq 1 ] || [ $ZENITY_EXIT_CODE -eq 5 ]; then
#     # Usuario pulsó CANCEL o cerró la ventana → salir del script
#     echo "Ejecución cancelada por el usuario antes de iniciar ROS2." >> "$LOG"
#     kill -SIGINT $MICRO_ROS_PID
#     kill -P $MICRO_ROS_PID
#     wait $MICRO_ROS_PID 2>/dev/null
#     exit 0
# fi

# ================================
# Lanzar ROS2 en subproceso
# ================================
setsid ros2 launch nimble nimble_launch_sim.py >>"$LOG" 2>&1 &
#setsid ros2 launch nimble nimble_launch.py >>"$LOG" 2>&1 &
ROS_PID=$!
setsid ros2 launch nimble_cdpr cdpr_control_launch.py >>"$LOG" 2>&1 &
CDPR_PID=$!

# ================================
# Lista de nodos a verificar
# ================================
#EXPECTED_NODES=("h3_can_to_ros_node" "hmi" "NN_service" "cartesian_traj_server" "states_machine" "gait_control" "control_MSD_or" "kinematic_model" "cdpr_controller" "controlST")
EXPECTED_NODES=("fake_H3_node" "hmi" "NN_service" "cartesian_traj_server" "states_machine" "gait_control" "control_MSD" "kinematic_model" "cdpr_controller")
TOTAL=${#EXPECTED_NODES[@]}

nodes_still_running() {
    for node in "${EXPECTED_NODES[@]}"; do
        if ros2 node list 2>/dev/null | grep -q "$node"; then
            return 0  # Aún hay nodos vivos
        fi
    done
    return 1  # No queda ninguno
}

# ================================
# Configuración de tiempo de espera por nodo
# ================================
MAX_WAIT_PER_NODE=4
SLEEP_INTERVAL=1

# ================================
# Archivo temporal para dashboard
# ================================
DASHBOARD_TMP=$(mktemp)
> $DASHBOARD_TMP

# ================================
# Ventana de progreso de verificación de nodos
# ================================
(
for NODE in "${EXPECTED_NODES[@]}"; do
    echo "# Verificando nodo: $NODE..."
    SEEN=0
    for ((i=0;i<MAX_WAIT_PER_NODE;i+=SLEEP_INTERVAL)); do
        if ros2 node list | grep -q "$NODE"; then
            SEEN=1
            break
        fi
        sleep $SLEEP_INTERVAL
    done
    if [ $SEEN -eq 1 ]; then
        STATUS="✅"
    else
        STATUS="❌"
    fi
    echo -e "$STATUS\t$NODE" >> $DASHBOARD_TMP
    PERCENT=$(( ( $(grep -c "" $DASHBOARD_TMP) * 100 / TOTAL ) ))
    echo $PERCENT
done
) | zenity --progress --title="Nimble: Inicializando nodos" --percentage=0 --auto-close --width=500

# ================================
# Recalcular ALL_OK a partir del DASHBOARD_TMP
# ================================
ALL_OK=1
while IFS=$'\t' read -r STATUS NODE; do
    if [ "$STATUS" != "✅" ]; then
        ALL_OK=0
        break
    fi
done < $DASHBOARD_TMP


shutdown_nimble() {
    # ==== CIERRE DEL SISTEMA ====
    kill -SIGINT $ROS_PID
    pkill -P $ROS_PID

    kill -SIGINT $CDPR_PID
    pkill -P $CDPR_PID
    kill -TERM -- -$CDPR_PID
    
    kill -SIGINT $MICRO_ROS_PID
    kill -P $MICRO_ROS_PID

    HMI_PID=$(ps -eo pid,cmd | grep "[n]imble/lib/nimble/hmi.py" | awk '{print $1}')
    if [ -n "$HMI_PID" ]; then
        echo "Cerrando HMI PID=$HMI_PID" >> "$LOG"
        kill -TERM "$HMI_PID" 2>/dev/null
        sleep 0.5
        kill -9 "$HMI_PID" 2>/dev/null
    fi

    # # ==== CIERRE COMUNICACIONES ====
    # #CAN
    # sudo ip link set can0 down
    # sudo ip link set can1 down      
    # #ST- modo 16 activa el cierre interno del nodo en la ST      
    # ros2 topic pub --once /ControlMode std_msgs/msg/Float32 "{data: 16.0}"
    # sleep 2
    # pkill -f "micro_ros_agent serial -b 115200 --dev /dev/ttyACM0"           
    echo "Dashboard cancelado, ROS2 detenido" >> "$LOG"
    rm $DASHBOARD_TMP
    (
    START_TIME=$(date +%s)
    TIMEOUT=30
    while nodes_still_running; do
        ELAPSED=$(( $(date +%s) - START_TIME ))
        if [ "$ELAPSED" -ge "$TIMEOUT" ]; then
            echo "# Tiempo máximo de espera alcanzado (10 segundos)"
            break
        fi                
        echo "# Cerrando el sistema. Por favor, espere..."
        sleep 1
        done
    ) | zenity --progress \
        --title="Cerrando sistema Nimble" \
        --text="Cerrando el sistema. Por favor, espere..." \
        --pulsate \
        --no-cancel \
        --auto-close \
        --width=400
}
# ================================
# Función para mostrar dashboard con Zenity --list
# ================================
show_dashboard() {
    while true; do
        ZENITY_EXIT=$(zenity --list \
            --title="Lista de nodos del sistema:" \
            --width=500 --height=300 \
            --ok-label="INICIAR" \
            --cancel-label="CERRAR" \
            --column="Estado" --column="Nodo" $(awk '{print $1, $2}' $DASHBOARD_TMP))

        if [ $? -eq 1 ]; then
            shutdown_nimble
            exit 0
        fi

        if [ $ALL_OK -eq 1 ]; then
            # Todos nodos activos → abrir web
            xdg-open http://127.0.0.1:5000/ >>"$LOG" 2>&1
            echo "Web abierta correctamente" >> "$LOG"
            break
        else
            # Algún nodo inactivo → mostrar advertencia y dashboard permanece
            zenity --warning --title="Nimble" --text="Algunos nodos no están activos. Cancele y reinicie el sistema"
        fi
    done
}

show_dashboard

FIRST_OK=0

while [ $FIRST_OK -eq 0 ]; do

    # Primera ventana (info simulada con una pregunta)
    zenity --question \
        --title="Finalizar el sistema NIMBLE" \
        --text="Presione CLOSE si desea detener el sistema de forma segura." \
        --ok-label="CLOSE" \
        --cancel-label=""

    FIRST_CODE=$?

    if [ $FIRST_CODE -eq 0 ]; then
        # El usuario pulsó OK → ir a la segunda ventana
        zenity --question \
            --title="Confirmar de cierre" \
            --text="⚠️ ATENCIÓN ⚠️\n\nSe va a detener el sistema Nimble.\n\nAsegúrese de haber colocado los seguros manuales del sistema de cables.\n\n¿Desea continuar?" \
            --ok-label="Sí, cerrar" \
            --cancel-label="No"

        CONFIRM_CODE=$?

        if [ $CONFIRM_CODE -eq 0 ]; then
            shutdown_nimble
            # Cerrar solo la pestaña de Chrome que tiene la web del HMI
            CHROME_PIDS=$(ps -eo pid,cmd | grep "[c]hrome.*127.0.0.1:5000" | awk '{print $1}')

            if [ -n "$CHROME_PIDS" ]; then
                echo "Cerrando Chrome PIDs de la pestaña HMI: $CHROME_PIDS" >> "$LOG"
                for PID in $CHROME_PIDS; do
                    kill -SIGTERM $PID 2>/dev/null
                    sleep 0.5
                    kill -9 $PID 2>/dev/null
                done
            fi
            exit 0
        else
            # Se canceló la segunda ventana → volver a la primera
            FIRST_OK=0
        fi

    else
        # Se canceló o cerró la primera ventana → reaparecer
        FIRST_OK=0
    fi

done

