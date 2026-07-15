import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node
import xacro

def generate_launch_description():

    # ── Paths ──────────────────────────────────────────────────
    pkg_path    = get_package_share_directory('vacuum_robot_description')
    nav2_pkg    = get_package_share_directory('nav2_bringup')
    gazebo_pkg  = get_package_share_directory('gazebo_ros')

    # Your saved map
    map_file = os.path.join(pkg_path, 'maps', 'living_room.yaml')

    # Nav2 config
    nav2_params = os.path.join(pkg_path, 'config', 'nav2_params.yaml')

    # Robot description
    xacro_file  = os.path.join(pkg_path, 'urdf', 'vacuum_robot.urdf.xacro')
    robot_description = xacro.process_file(xacro_file).toxml()

    return LaunchDescription([

        # ── 1. Gazebo ──────────────────────────────────────────
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(gazebo_pkg, 'launch', 'gazebo.launch.py')
            ),
            launch_arguments={
                'world': os.path.join(pkg_path, 'worlds', 'living_room.world')
            }.items()
        ),

        # ── 2. Robot State Publisher ───────────────────────────
        Node(
            package='robot_state_publisher',
            executable='robot_state_publisher',
            name='robot_state_publisher',
            parameters=[{
                'robot_description': robot_description,
                'use_sim_time': True
            }]
        ),

        # ── 3. Spawn Robot in Gazebo ───────────────────────────
        Node(
            package='gazebo_ros',
            executable='spawn_entity.py',
            arguments=[
                '-topic', 'robot_description',
                '-entity', 'vacuum_robot',
                '-x', '0.0',
                '-y', '0.0',
                '-z', '0.1'
            ],
            output='screen'
        ),

        # ── 4. Nav2 Bringup ────────────────────────────────────
      IncludeLaunchDescription(
    PythonLaunchDescriptionSource(
        os.path.join(nav2_pkg, 'launch', 'bringup_launch.py')
    ),
    launch_arguments={
        'map': map_file,
        'params_file': nav2_params,
        'use_sim_time': 'True',
        'autostart': 'True',
    }.items()
),

    ])