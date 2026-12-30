from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition, UnlessCondition
from launch.launch_description_sources import AnyLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():

    # Launch argument
    control_orientation = LaunchConfiguration('control_orientation')

    declare_arg = DeclareLaunchArgument(
        'control_orientation',
        default_value='false',
        description='Enable 6D control (orientation + position)'
    )

    # Paths to launch files
    pkg_kinematic = FindPackageShare('kinematic_controller')

    launch_3d = PathJoinSubstitution([
        pkg_kinematic,
        'launch',
        '3d.launch.xml'
    ])

    launch_6d = PathJoinSubstitution([
        pkg_kinematic,
        'launch',
        '6d.launch.xml'
    ])

    # Include 3D launch (when false)
    include_3d = IncludeLaunchDescription(
        AnyLaunchDescriptionSource(launch_3d),
        condition=UnlessCondition(control_orientation)
    )

    # Include 6D launch (when true)
    include_6d = IncludeLaunchDescription(
        AnyLaunchDescriptionSource(launch_6d),
        condition=IfCondition(control_orientation)
    )

    return LaunchDescription([
        declare_arg,
        include_3d,
        include_6d
    ])
