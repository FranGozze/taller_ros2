from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import AnyLaunchDescriptionSource
from launch.substitutions import Command, LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument(
            'laberinto_launch',
            default_value='/root/ros2_ws/volumen/clase3/laberinto_nav.xml'),
        IncludeLaunchDescription(
            AnyLaunchDescriptionSource(LaunchConfiguration('laberinto_launch'))),
        Node(
            package='robot_state_publisher',
            executable='robot_state_publisher',
            name='burger_antenna_state_publisher',
            parameters=[{
                'robot_description': Command([
                    'xacro ',
                    PathJoinSubstitution([
                        FindPackageShare('taller_final'),
                        'urdf',
                        'burger_antenna.urdf.xacro',
                    ]),
                ]),
                'use_sim_time': True,
            }],
            output='screen',
        ),
        Node(package='taller_final', executable='detector', output='screen'),
        Node(package='taller_final', executable='explorador', output='screen'),
        Node(package='taller_final', executable='comparador', output='screen'),
    ])
