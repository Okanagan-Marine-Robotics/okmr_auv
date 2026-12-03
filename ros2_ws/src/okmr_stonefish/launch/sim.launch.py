import os
import re
import tempfile

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare

# Launch arguments substituted into the scenario as $(arg name).
# Defaults match the previous hard-coded values.
SCENARIO_ARGS = {
    'camera_width': ('640', 'colour camera width (px)'),
    'camera_height': ('480', 'colour camera height (px)'),
    'camera_rate': ('15.0', 'colour camera rate (Hz)'),
    'depth_width': ('640', 'depth camera width (px)'),
    'depth_height': ('480', 'depth camera height (px)'),
    'depth_rate': ('15.0', 'depth camera rate (Hz)'),
}

SIM_ARGS = {
    'scenario_name': ('simple.scn', 'scenario file in okmr_stonefish/data/scenarios'),
    'sim_rate': ('200.0', 'physics rate (Hz)'),
    'quality': ('high', 'render quality: low | medium | high'),
    'window_width': ('1200', 'window width (px)'),
    'window_height': ('800', 'window height (px)'),
    'gpu': ('default', 'default | nvidia (PRIME render offload on hybrid laptops)'),
}

NVIDIA_ENV = {'__NV_PRIME_RENDER_OFFLOAD': '1', '__GLX_VENDOR_LIBRARY_NAME': 'nvidia'}


def render_scenario(context):
    """Write the scenario with $(arg name) replaced by launch argument values.

    Stonefish only substitutes $(arg ...) inside <include> elements, so the top-level
    scenario is rendered here. Includes resolve relative to the data directory, so the
    rendered file can live anywhere.
    """
    data_dir = os.path.join(get_package_share_directory('okmr_stonefish'), 'data')
    name = LaunchConfiguration('scenario_name').perform(context)
    with open(os.path.join(data_dir, 'scenarios', name)) as f:
        text = f.read()

    values = {k: LaunchConfiguration(k).perform(context) for k in SCENARIO_ARGS}
    text = re.sub(r'\$\(arg (\w+)\)', lambda m: values.get(m.group(1), m.group(0)), text)

    fd, path = tempfile.mkstemp(prefix='okmr_', suffix='_' + name)
    with os.fdopen(fd, 'w') as f:
        f.write(text)
    return path, data_dir


def launch_simulator(context):
    scenario_path, data_dir = render_scenario(context)
    gpu = LaunchConfiguration('gpu').perform(context)
    if gpu not in ('default', 'nvidia'):
        raise ValueError(f"gpu must be 'default' or 'nvidia', got '{gpu}'")

    return [Node(
        package='stonefish_ros2',
        executable='stonefish_simulator',
        namespace='stonefish_ros2',
        name='stonefish_simulator',
        arguments=[
            data_dir,
            scenario_path,
            LaunchConfiguration('sim_rate').perform(context),
            LaunchConfiguration('window_width').perform(context),
            LaunchConfiguration('window_height').perform(context),
            LaunchConfiguration('quality').perform(context),
        ],
        additional_env=NVIDIA_ENV if gpu == 'nvidia' else {},
        output='log',
        remappings=[
            ('/stonefish/imu', '/camera1/camera1/imu'),
            ('/stonefish/front_camera/image_raw/image_color', '/camera1/camera1/image_raw'),
            ('/stonefish/front_camera/image_raw/camera_info', '/camera1/camera1/camera_info'),
            ('/stonefish/front_depth_camera/depth/image_depth', '/camera1/camera1/image_depth'),
            ('/stonefish/front_depth_camera/depth/camera_info', '/camera1/camera1/depth_camera_info'),
            ('/stonefish/down_camera/image_raw/image_color', '/camera2/camera2/image_raw'),
            ('/stonefish/down_camera/image_raw/camera_info', '/camera2/camera2/camera_info'),
            ('/stonefish/down_depth_camera/depth/image_depth', '/camera2/camera2/image_depth'),
            ('/stonefish/down_depth_camera/depth/camera_info', '/camera2/camera2/depth_camera_info'),
        ],
    )]


def generate_launch_description():
    args = [DeclareLaunchArgument(k, default_value=d, description=desc)
            for k, (d, desc) in {**SIM_ARGS, **SCENARIO_ARGS}.items()]

    return LaunchDescription(args + [
        OpaqueFunction(function=launch_simulator),
        Node(
            package='okmr_stonefish',
            executable='sim_adaptor',
        ),
        # Static transforms for coordinate frame conversion
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource([
                PathJoinSubstitution([FindPackageShare('okmr_stonefish'), 'launch',
                                      'static_transforms.launch.py'])
            ])
        ),
    ])
