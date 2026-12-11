#!/usr/bin/env python3

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    scenario = LaunchConfiguration("scenario_name")
    use_bottom = LaunchConfiguration("bottom")
    use_rviz = LaunchConfiguration("rviz")

    sim = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution(
                [FindPackageShare("okmr_stonefish"), "launch", "sim.launch.py"]
            )
        ),
        launch_arguments={"scenario_name": scenario}.items(),
    )

    dead_reckoning = Node(
        package="okmr_navigation",
        executable="dead_reckoning",
        output="screen",
        remappings=[
            ("/imu", "/camera1/camera1/imu"),
        ],
    )

    front_depth_to_pointcloud_node = Node(
        package="okmr_mapping",
        executable="depth_to_pointcloud",
        name="front_depth_to_pointcloud_node",
        output="screen",
        parameters=[
            {
                "max_dist": 7.0,
                "min_dist": 0.1,
                "use_mask": False,
                "use_rgb": True,
                "leaf_size": 0.05,
                "median_kernel": 5,
            }
        ],
        remappings=[
            ("/rgb", "/camera1/camera1/image_raw"),
            ("/depth", "/camera1/camera1/image_depth"),
            ("/camera_info", "/camera1/camera1/depth_camera_info"),
            ("/pointcloud", "/front/pointcloud"),
        ],
    )

    bottom_depth_to_pointcloud_node = Node(
        package="okmr_mapping",
        executable="depth_to_pointcloud",
        name="bottom_depth_to_pointcloud_node",
        output="screen",
        condition=IfCondition(use_bottom),
        parameters=[
            {
                "max_dist": 7.0,
                "min_dist": 0.1,
                "use_mask": False,
                "use_rgb": True,
                "leaf_size": 0.05,
                "median_kernel": 5,
            }
        ],
        remappings=[
            ("/rgb", "/camera2/camera2/image_raw"),
            ("/depth", "/camera2/camera2/image_depth"),
            ("/camera_info", "/camera2/camera2/depth_camera_info"),
            ("/pointcloud", "/bottom/pointcloud"),
        ],
    )

    rviz = Node(
        package="rviz2",
        executable="rviz2",
        name="rviz2",
        output="log",
        condition=IfCondition(use_rviz),
        arguments=[
            "-d",
            PathJoinSubstitution(
                [FindPackageShare("okmr_mapping"), "rviz", "stonefish_mapping.rviz"]
            ),
        ],
    )

    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "scenario_name",
                default_value="simple.scn",
                description="Stonefish scenario file",
            ),
            DeclareLaunchArgument(
                "bottom",
                default_value="false",
                description="Also run bottom camera depth_to_pointcloud",
            ),
            DeclareLaunchArgument(
                "rviz", default_value="false", description="Launch rviz2"
            ),
            sim,
            dead_reckoning,
            front_depth_to_pointcloud_node,
            bottom_depth_to_pointcloud_node,
            rviz,
        ]
    )
