import os

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory


def generate_launch_description():
    pkg_name = 'bumperobot_localization_cus'
    pkg_share = get_package_share_directory(pkg_name)

    use_sim_time = LaunchConfiguration('use_sim_time')
    gtsam_config = LaunchConfiguration('gtsam_config')

    use_sim_time_arg = DeclareLaunchArgument(
        'use_sim_time',
        default_value='true'
    )

    gtsam_config_arg = DeclareLaunchArgument(
        'gtsam_config',
        default_value=os.path.join(
            pkg_share,
            'config',
            'gtsam_online_mapping.yaml'
        ),
        description='Path to GTSAM configuration file'
    )

    gtsam_node = Node(
        package=pkg_name,
        executable='gtsam_node',
        name='gtsam_fusion_node',
        output='screen',
        parameters=[
            gtsam_config,
            {'use_sim_time': use_sim_time}
        ]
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
        gtsam_config_arg,
        gtsam_node,
        trajectory_logger_node
    ])