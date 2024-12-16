from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():
    return LaunchDescription([
        Node(
            package='cirtesu_auv_control',
            executable='predefined_positions',
            name='predefined_positions',
            output='screen',
            parameters=[
                'config/alpha_positions.yaml'
            ]
        )
    ])
