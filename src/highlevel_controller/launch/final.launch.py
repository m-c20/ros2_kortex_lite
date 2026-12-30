from launch import LaunchDescription
from launch_ros.actions import Node
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource, AnyLaunchDescriptionSource
from launch.substitutions import PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare

def generate_launch_description():
    # 1. Start the simulation (Requirement 1)
    include_kortex_sim = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([
            PathJoinSubstitution([FindPackageShare('kortex_sim'), 'launch', 'final.launch.py'])
        ])
    )

    # 2. Start your Potential Field Servers 
    # Instead of calling a6/6d (which crashes), call the server launches directly
    pkg_pf = FindPackageShare('highlevel_controller')    
    include_server = IncludeLaunchDescription(
        AnyLaunchDescriptionSource([
            PathJoinSubstitution([pkg_pf, 'launch', 'a6.launch.py'])
        ])
    )

    # 3. Add your Coordinator Client (Requirement 2)
    coordinator = Node(
        package='potential_field',
        executable='final_client',
        output='screen',
        parameters=[{'yaml_file': PathJoinSubstitution([
        FindPackageShare('potential_field'),
        'config',
        'final.yaml'
        ]), 
	'use_sim_time': True
    }]
        # If your client needs to find the YAML, you can also pass it as a parameter here
        # parameters=[{'yaml_path': '...'}] 
    )

    return LaunchDescription([
        include_kortex_sim,
        include_server,
        coordinator
    ])
