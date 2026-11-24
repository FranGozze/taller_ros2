from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import AnyLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument(
            'laberinto_launch',
            default_value='/root/ros2_ws/volumen/clase3/laberinto_nav.xml'),
        DeclareLaunchArgument(
            'gui',
            default_value='false',
            description='Lanza la interfaz grafica de Gazebo'),
        DeclareLaunchArgument(
            'rviz',
            default_value='true',
            description='Lanza RViz'),
        DeclareLaunchArgument(
            'nav2_log_level',
            default_value='fatal',
            description='Nivel de log de Nav2 (usa fatal para reducir al mínimo los mensajes)'),
        IncludeLaunchDescription(
            AnyLaunchDescriptionSource(LaunchConfiguration('laberinto_launch')),
            launch_arguments={
                'gui': LaunchConfiguration('gui'),
                'rviz': LaunchConfiguration('rviz'),
                'nav2_log_level': LaunchConfiguration('nav2_log_level'),
            }.items()),
        Node(package='taller_final', executable='detector', output='screen'),
        Node(package='taller_final', executable='explorador', output='screen'),
        Node(package='taller_final', executable='comparador', output='screen'),
    ])
