from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, LogInfo
from launch.conditions import IfCondition, UnlessCondition
from launch.launch_description_sources import AnyLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare

def generate_launch_description():
    control_orientation = LaunchConfiguration('control_orientation')

    declare_arg = DeclareLaunchArgument(
        'control_orientation',
        default_value='false',
        description='Enable 6D control (orientation + position)'
    )

    # Kinematic controller paths
    pkg_kinematic = FindPackageShare('kinematic_controller')
    launch_3d = PathJoinSubstitution([pkg_kinematic, 'launch', '3d.launch.xml'])
    launch_6d = PathJoinSubstitution([pkg_kinematic, 'launch', '6d.launch.xml'])

    # Include 3D if control_orientation == 'false'
    include_3d = IncludeLaunchDescription(
        AnyLaunchDescriptionSource(launch_3d),
        condition=UnlessCondition(control_orientation)
    )

    # Include 6D if control_orientation == 'true'
    include_6d = IncludeLaunchDescription(
        AnyLaunchDescriptionSource(launch_6d),
        condition=IfCondition(control_orientation)
    )

    # Debug logs
    #log_value = LogInfo(msg=["[DEBUG] control_orientation = ", control_orientation])
    log_value = LogInfo(msg=["[DEBUG] FINAL control_orientation = '", control_orientation, "'"])
    log_3d = LogInfo(msg="[DEBUG] Launching 3D (task)", condition=UnlessCondition(control_orientation))
    log_6d = LogInfo(msg="[DEBUG] Launching 6D (action server)", condition=IfCondition(control_orientation))

    return LaunchDescription([
        declare_arg,
        log_value,
        log_3d,
        include_3d,
        log_6d,
        include_6d,
    ])
