import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

def generate_launch_description():
    pkg_control = get_package_share_directory('target_follower_control')
    params_file = os.path.join(pkg_control, 'config', 'controller_params.yaml')
    use_sim_time = LaunchConfiguration('use_sim_time', default='true')

    controller_node = Node(
        package='target_follower_control',
        executable='follower_controller_node',
        name='target_follower_controller',
        parameters=[params_file, {'use_sim_time': use_sim_time}],
        output='screen'
    )

    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        controller_node
    ])
