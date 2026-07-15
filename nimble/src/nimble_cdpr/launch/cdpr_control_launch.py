from launch import LaunchDescription
from launch_ros.actions import Node
import os
from ament_index_python.packages import get_package_share_directory

def generate_launch_description():
    # config = os.path.join(
    #     get_package_share_directory('nimble'),
    #     'config',
    #     'paciente.yaml'
    #     )

    return LaunchDescription([
        # Controller node
        Node(
            package="nimble_cdpr",
            executable="cdpr_controller",
            name="cdpr_controller",
            output="screen",
            emulate_tty=True,
            parameters=[
                {"w": 0.47}, # 0.36 Width of the enf-effector = HIP distance in Exoskeleton
                {"h": 0.08}, # 0.035 Height of the end-effector
                {"Offset_hip": 0.15}, # 0.15 Offset of the hip in the z-axis
                {"tol_lin": 0.03},  # TEST VALIDACION
                {"Ts": 0.01},
                {"N_motors": 4},
                {"MotorIDs": [1, 2, 4, 8]},
                {"port_name": "can1"},
                #PIV parameters (FERNANDO)
                # {"Kp": [1.1, 1.1, 1.1, 1.1]},
                # {"Kd": [0.019, 0.019, 0.019, 0.019]},
                # {"Ki": [0.2, 0.2, 0.2, 0.2]},
                #PID BUENO (Juan Alejandro) TEST CONFERENCIA
                # {"Kp": [0.4, 0.4, 0.4, 0.4]},
                # {"Kd": [0.05, 0.05, 0.05, 0.05]},
                # {"Ki": [2.0 , 2.0, 2.0, 2.0]},
                {"Kp": [0.85, 0.85, 0.85, 0.85]},
                {"Kd": [0.05, 0.05, 0.05, 0.05]},
                {"Ki": [1.1 , 1.1, 1.1, 1.1]},
            ],
            remappings=[
                ("cdpr/MState", "global_state"),
                ("cdpr/HMI_cables", "hmi_cables"),
                ("cdpr/cartesian_target", "cartesian_target"),
                ("cdpr/pelvis_SP", "pelvisSP"),
                ("cdpr/cartesian_state", "cartesian_state")    
            ]
        )
            
    ])
