from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():
    nodes = [
        Node(
            package='sbus',
            executable='sbus_worker',
            name='sbus_node',
        ),
        Node(
            package='dynamixel_worker',
            executable='dynamixel_worker',
            name='dynamixel_node',
        ),
        Node(
            package='arm_changer',
            executable='arm_changer',
            name='arm_changing_node',
        ),
    ]

    return LaunchDescription(nodes)
