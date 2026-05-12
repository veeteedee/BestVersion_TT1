import os
from launch import LaunchDescription
from ament_index_python.packages import get_package_share_directory
from launch_ros.actions import Node
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration

def generate_launch_description():
    pkg_name = 'bumperobot_localization_cus_test'

    use_sim_time_arg = DeclareLaunchArgument(
        'use_sim_time',
        default_value='true',
        description='Su dung thoi gian cua rosbag thay vi dong ho may tinh'
    )
    
    use_sim_time = LaunchConfiguration('use_sim_time')

    ekf_config_path = os.path.join(
        get_package_share_directory(pkg_name),
        'config',
        'ekf_custom.yaml'
    )

    imu_republisher_node = Node(
        package=pkg_name,
        executable='imu_republisher',
        name='imu_republisher_node',
        output='screen',
        parameters=[{'use_sim_time': use_sim_time}]
    )

    ekf_node = Node(
        package='robot_localization',
        executable='ekf_node',
        name='ekf_filter_node',
        output='screen',
        parameters=[
            ekf_config_path,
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
        imu_republisher_node,
        ekf_node,
        trajectory_logger_node
    ])