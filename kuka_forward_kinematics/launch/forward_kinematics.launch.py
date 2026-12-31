from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
import os

def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('output_dir',
            default_value=os.path.expanduser('~/kuka_fk_plots')),
        DeclareLaunchArgument('workspace_samples', default_value='3000'),
        DeclareLaunchArgument('z_slice', default_value='0.5'),
        Node(
            package='kuka_forward_kinematics',
            executable='fk_node',
            name='fk_node',
            output='screen',
        ),
        Node(
            package='kuka_forward_kinematics',
            executable='fk_plotter',
            name='fk_plotter',
            output='screen',
            parameters=[{
                'output_dir': LaunchConfiguration('output_dir'),
                'workspace_samples': LaunchConfiguration('workspace_samples'),
                'z_slice': LaunchConfiguration('z_slice'),
            }]
        ),
    ])
