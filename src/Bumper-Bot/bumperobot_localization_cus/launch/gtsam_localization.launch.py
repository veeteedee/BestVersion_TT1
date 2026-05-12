import os
from launch import LaunchDescription
from launch_ros.actions import Node
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration

def generate_launch_description():
    pkg_name = 'bumperobot_localization_cus' # Nhớ sửa typo nếu có

    use_sim_time = LaunchConfiguration('use_sim_time')
    use_sim_time_arg = DeclareLaunchArgument('use_sim_time', default_value='true')

    gtsam_node = Node(
        package=pkg_name,
        executable='gtsam_node',
        name='gtsam_fusion_node',
        output='screen',
        parameters=[{'use_sim_time': use_sim_time}]
    )

    trajectory_logger_node = Node(
        package=pkg_name,
        executable='trajectory_logger',
        name='trajectory_logger_node',
        output='screen',
        parameters=[{'use_sim_time': use_sim_time}]
    )

    return LaunchDescription([
        use_sim_time_arg,
        gtsam_node,
        trajectory_logger_node
    ])