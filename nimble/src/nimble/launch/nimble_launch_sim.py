from launch import LaunchDescription
from launch_ros.actions import Node
import os
import yaml
from ament_index_python.packages import get_package_share_directory

def generate_launch_description():
    config = os.path.join(
        get_package_share_directory('nimble'),
        'config',
        'paciente.yaml'
        )
    # Cargar YAML
    with open(config, 'r') as f:
        config_data = yaml.safe_load(f)

    # Función recursiva para convertir enteros a float
    def ints_to_floats(d):
        if isinstance(d, dict):
            return {k: ints_to_floats(v) for k, v in d.items()}
        elif isinstance(d, list):
            return [ints_to_floats(x) for x in d]
        elif isinstance(d, int):
            return float(d)
        else:
            return d

    # Convertir todos los ints a float
    processed_config = ints_to_floats(config_data['hmi']['ros__parameters'])

    return LaunchDescription([
        # CAN comunicaion with H3
        
        #Node(
        #   package="h3_over_can",
        #   executable="h3_can_to_ros_node",
        #   name="h3_can_to_ros_node",
        #   output="screen",
        #   emulate_tty=True,
        #   parameters=[
        #       {"port_name": "can0"},
        #   ]
        #),
        Node(
           package="nimble",
           executable="fake_H3_node",
           name="fake_H3_node",
           output="log",
           emulate_tty=True,
            
        ),
        Node( package="nimble",
           executable="hmi.py",
           name="hmi",
           output="screen",
           emulate_tty=True,
           parameters=[processed_config]
	),       
       Node(
            package='nimble',
            executable='NN_service.py',
            name='NN_service',
            output='screen'
        ),
       Node(
           package="nimble",
            executable="cartesian_traj_server",
            name="cartesian_traj_server",
            output="log",
            emulate_tty=True,
            
        ),
        Node(
            package="nimble",
            executable="states_machine",
           name="states_machine",
           output="log",
            emulate_tty=True,
            
        ),
        Node(
            package="nimble",
            executable="gait_control",
            name="gait_control",
            output="log",
            emulate_tty=True,
            
        ),
            
        Node(
           package="nimble",
           executable="control_MSD",
           name="control_MSD",
           output="log",
           emulate_tty=True,
            
        ),
       Node(
            package="nimble",
            executable="kinematic_model",
            name="kinematic_model",
            output="log",
            emulate_tty=True,
            
        )
            
    ])
