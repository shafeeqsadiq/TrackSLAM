#!/usr/bin/env python3
"""
Master Bringup Launch File: Dynamic Target Tracker & Follower Robot
Orchestrates:
1. Gazebo simulation with enclosed arena and obstacle pillars
2. Differential drive robot state publisher and URDF spawning
3. Red target ball model spawning
4. Online 2D LiDAR SLAM (slam_toolbox)
5. Visual Perception & Target Tracker (Python / OpenCV)
6. Dual-Loop PID Follower & Reactive Obstacle Avoidance (C++)
7. Target Autonomous Mover Node (Dynamic trajectory)
8. RViz2 Visualizer Dashboard
"""

import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, DeclareLaunchArgument, GroupAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
import xacro

def generate_launch_description():
    # Package directories
    pkg_gazebo_ros = get_package_share_directory('gazebo_ros')
    pkg_description = get_package_share_directory('target_follower_description')
    pkg_gazebo = get_package_share_directory('target_follower_gazebo')
    pkg_slam = get_package_share_directory('target_follower_slam')
    pkg_perception = get_package_share_directory('target_follower_perception')
    pkg_control = get_package_share_directory('target_follower_control')

    # Launch Configurations
    use_sim_time = LaunchConfiguration('use_sim_time', default='true')
    enable_slam = LaunchConfiguration('enable_slam', default='true')
    enable_rviz = LaunchConfiguration('enable_rviz', default='true')
    enable_target_mover = LaunchConfiguration('enable_target_mover', default='true')
    target_mode = LaunchConfiguration('target_mode', default='circle') # 'circle', 'figure8', 'patrol'

    # File paths
    world_path = os.path.join(pkg_gazebo, 'worlds', 'tracking_arena.world')
    slam_params_path = os.path.join(pkg_slam, 'config', 'mapper_params_online_async.yaml')
    rviz_config_path = os.path.join(pkg_slam, 'rviz', 'tracker_bot.rviz')
    perception_params_path = os.path.join(pkg_perception, 'config', 'tracker_params.yaml')
    control_params_path = os.path.join(pkg_control, 'config', 'controller_params.yaml')

    # Robot Xacro parsing
    robot_xacro = os.path.join(pkg_description, 'urdf', 'tracker_bot.urdf.xacro')
    robot_desc = xacro.process_file(robot_xacro).toxml()

    # 1. Gazebo Server & Client
    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_gazebo_ros, 'launch', 'gazebo.launch.py')
        ),
        launch_arguments={'world': world_path, 'verbose': 'true'}.items()
    )

    # 2. Robot State Publisher (publishes /robot_description and TF)
    robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        name='robot_state_publisher',
        output='screen',
        parameters=[{
            'robot_description': robot_desc,
            'use_sim_time': use_sim_time
        }]
    )

    # 3. Spawn Tracker Robot in Gazebo
    spawn_robot = Node(
        package='gazebo_ros',
        executable='spawn_entity.py',
        arguments=[
            '-topic', 'robot_description',
            '-entity', 'tracker_bot',
            '-x', '0.0',
            '-y', '0.0',
            '-z', '0.08',
            '-Y', '0.0'
        ],
        output='screen'
    )

    # 4. Spawn Target Ball in front of the robot
    spawn_target = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(
                pkg_gazebo,
                'launch',
                'spawn_target.launch.py'
            )
        ),
        launch_arguments={
            'x_pose': '1.6',
            'y_pose': '0.0',
            'z_pose': '0.05'
        }.items()
    )


    # 5. SLAM Toolbox Online Async Mapping Node
    slam_node = Node(
        package='slam_toolbox',
        executable='async_slam_toolbox_node',
        name='slam_toolbox',
        parameters=[
            slam_params_path,
            {'use_sim_time': use_sim_time}
        ],
        output='screen'
    )

    # 6. Perception Node (Python / OpenCV)
    perception_node = Node(
        package='target_follower_perception',
        executable='visual_target_tracker',
        name='visual_target_tracker',
        parameters=[
            perception_params_path,
            {'use_sim_time': use_sim_time}
        ],
        output='screen'
    )

    # 7. Control Node (C++ Dual-loop PID & LiDAR Safety Reflex)
    control_node = Node(
        package='target_follower_control',
        executable='follower_controller_node',
        name='target_follower_controller',
        parameters=[
            control_params_path,
            {'use_sim_time': use_sim_time}
        ],
        output='screen'
    )

    # 8. Dynamic Target Mover Node
    target_mover_node = Node(
        package='target_follower_gazebo',
        executable='target_mover.py',
        name='target_mover',
        parameters=[{
            'mode': target_mode,
            'linear_speed': 0.25,
            'angular_speed': 0.50,
            'patrol_radius': 1.6,
            'use_sim_time': use_sim_time
        }],
        output='screen'
    )

    # 9. RViz2 Visualization Dashboard
    rviz_node = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        arguments=['-d', rviz_config_path],
        parameters=[{'use_sim_time': use_sim_time}],
        output='screen'
    )

    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='true', description='Use Gazebo simulation clock'),
        DeclareLaunchArgument('enable_slam', default_value='true', description='Enable SLAM toolbox mapping'),
        DeclareLaunchArgument('enable_rviz', default_value='true', description='Launch RViz2 dashboard'),
        DeclareLaunchArgument('enable_target_mover', default_value='true', description='Launch autonomous target mover'),
        DeclareLaunchArgument('target_mode', default_value='figure8', description='Target trajectory mode (circle/figure8/patrol)'),

        gazebo,
        robot_state_publisher,
        spawn_robot,
        spawn_target,
        slam_node,
        perception_node,
        control_node,
        target_mover_node,
        rviz_node
    ])
