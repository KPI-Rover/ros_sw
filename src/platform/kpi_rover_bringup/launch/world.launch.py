import subprocess

from launch import LaunchDescription
from launch.actions import (
    AppendEnvironmentVariable, DeclareLaunchArgument, IncludeLaunchDescription, LogInfo, OpaqueFunction,
    SetLaunchConfiguration)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution, PythonExpression
from launch_ros.substitutions import FindPackageShare

from kpi_rover_worlds import world_info


def world_file(context):
    return [SetLaunchConfiguration('world', world_info.build(context.launch_configurations['world'], {}))]


def sensor_engine(context):
    """ogre is easier for the processor than ogre2. With a graphics card in WSL (D3D12) the lidar of ogre is blind."""
    engine = 'ogre2'
    if context.launch_configurations['light'] == 'true':
        try:
            renderer = subprocess.run(['glxinfo', '-B'], capture_output=True, text=True, timeout=30).stdout
        except (OSError, subprocess.TimeoutExpired):
            renderer = ''
        if 'llvmpipe' in renderer:
            engine = 'ogre'
    return [LogInfo(msg=f'Gazebo draws the camera and the lidar with {engine}'),
            SetLaunchConfiguration('sensor_engine', engine)]


def generate_launch_description():
    pkg_description = FindPackageShare('kpi_rover_description')
    pkg_ros_gz_sim = FindPackageShare('ros_gz_sim')

    world = LaunchConfiguration('world')
    gui = LaunchConfiguration('gui')

    declared_arguments = [
        DeclareLaunchArgument(
            'world', default_value='room',
            description='World of kpi_rover_worlds (python3 -m kpi_rover_worlds.world_info) or path to a world file'),
        DeclareLaunchArgument(
            'gui', default_value='true',
            description='Start the Gazebo GUI (otherwise headless server only)'),
        DeclareLaunchArgument(
            'light', default_value='false', choices=['true', 'false'],
            description='Settings for a slow computer: simpler drawing of the camera and the lidar'),
    ]

    # Lets Gazebo resolve model://kpi_rover_description/meshes/...
    gz_resource_path = AppendEnvironmentVariable(
        'GZ_SIM_RESOURCE_PATH',
        PathJoinSubstitution([pkg_description, '..']),
    )

    # '-s' runs the server only (headless)
    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution([pkg_ros_gz_sim, 'launch', 'gz_sim.launch.py'])),
        launch_arguments={
            'gz_args': [
                '-r -v3 --render-engine-server ', LaunchConfiguration('sensor_engine'), ' ',
                PythonExpression(["'' if '", gui, "' == 'true' else '-s '"]),
                world,
            ],
            'on_exit_shutdown': 'true',
        }.items(),
    )

    return LaunchDescription(declared_arguments + [
        gz_resource_path,
        OpaqueFunction(function=world_file),
        OpaqueFunction(function=sensor_engine),
        gazebo,
    ])
