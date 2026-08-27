import os
import tempfile

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
import xacro


def generate_launch_description():
    pkg_desc = get_package_share_directory('target_follower_description')

    target_xacro = os.path.join(
        pkg_desc,
        'urdf',
        'target_ball.urdf.xacro'
    )

    # Process Xacro -> URDF
    target_description_config = xacro.process_file(target_xacro).toxml()

    # Write URDF to a temporary file because Humble's
    # gazebo_ros/spawn_entity.py expects -file, -topic,
    # -database or -stdin (not -string).
    target_urdf_file = os.path.join(
        tempfile.gettempdir(),
        'target_ball.urdf'
    )

    with open(target_urdf_file, 'w') as f:
        f.write(target_description_config)

    x_pose = LaunchConfiguration('x_pose')
    y_pose = LaunchConfiguration('y_pose')
    z_pose = LaunchConfiguration('z_pose')

    spawn_target_entity = Node(
        package='gazebo_ros',
        executable='spawn_entity.py',
        arguments=[
            '-file', target_urdf_file,
            '-entity', 'target_ball',
            '-x', x_pose,
            '-y', y_pose,
            '-z', z_pose
        ],
        output='screen'
    )

    return LaunchDescription([
        DeclareLaunchArgument(
            'x_pose',
            default_value='1.6'
        ),
        DeclareLaunchArgument(
            'y_pose',
            default_value='0.0'
        ),
        DeclareLaunchArgument(
            'z_pose',
            default_value='0.05'
        ),
        spawn_target_entity
    ])

