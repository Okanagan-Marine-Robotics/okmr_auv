from launch_ros.substitutions import FindPackageShare
from launch_ros.actions import Node
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import PathJoinSubstitution

def generate_launch_description():

    return LaunchDescription([
        # Launch the Unity simulation bridge
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource([
                PathJoinSubstitution([
                    FindPackageShare('okmr_sim'),
                    'launch',
                    'sim.launch.py'
                ])
            ])
        ),

        
        
        Node(
            package='okmr_navigation',
            executable='dead_reckoning',
            output='screen',
            remappings=[
                ('/imu', '/ogopogo/front/imu'),
            ]
        ),
        
    ])
