import launch
import launch_ros.actions

def generate_launch_description():
    return launch.LaunchDescription([
        launch_ros.actions.Node(
            package="h3_over_CAN",
            executable="h3_can_to_ros_node",
            name="h3_can_to_ros_node"
        )
    ])