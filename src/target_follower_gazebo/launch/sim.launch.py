import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, DeclareLaunchArgument
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

def generate_launch_description():
    pkg_gazebo_ros = get_package_share_directory('gazebo_ros')
    pkg_target_gazebo = get_package_share_directory('target_follower_gazebo')
    pkg_target_desc = get_package_share_directory('target_follower_description')

    use_sim_time = LaunchConfiguration('use_sim_time', default='true')
    world_file = os.path.join(pkg_target_gazebo, 'worlds', 'tracking_arena.world')

    # Gazebo Server & Client
    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_gazebo_ros, 'launch', 'gazebo.launch.py')
        ),
        launch_arguments={'world': world_file}.items()
    )

    # Robot State Publisher
    rsp = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_target_desc, 'launch', 'rsp.launch.py')
        ),
        launch_arguments={'use_sim_time': use_sim_time}.items()
    )

    # Spawn Robot
    spawn_robot = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_target_gazebo, 'launch', 'spawn_robot.launch.py')
        ),
        launch_arguments={'x_pose': '0.0', 'y_pose': '0.0', 'z_pose': '0.1'}.items()
    )

    # Spawn Target Ball
    spawn_target = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_target_gazebo, 'launch', 'spawn_target.launch.py')
        ),
        launch_arguments={'x_pose': '1.5', 'y_pose': '0.0', 'z_pose': '0.1'}.items()
    )

    # Target Mover Node
    target_mover_node = Node(
        package='target_follower_gazebo',
        executable='target_mover.py',
        name='target_mover',
        output='screen',
        parameters=[{'mode': 'circle', 'linear_speed': 0.3, 'angular_speed': 0.25}]
    )

    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        gazebo,
        rsp,
        spawn_robot,
        spawn_target,
        target_mover_node
    ])
