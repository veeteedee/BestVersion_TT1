import os
from launch import LaunchDescription
from ament_index_python.packages import get_package_share_directory
from launch_ros.actions import Node
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration

def generate_launch_description():
    # 1. Khai báo tên package
    pkg_name = 'bumperobot_localization_cus_test'

    # 2. Tham số thời gian mô phỏng (Bắt buộc = True khi chạy bag file)
    use_sim_time_arg = DeclareLaunchArgument(
        'use_sim_time',
        default_value='true',
        description='Sử dụng thời gian từ bag file'
    )
    use_sim_time = LaunchConfiguration('use_sim_time')

    # 3. Node 1: IMU Republisher (Sửa trục Z và gộp Accel/Gyro)
    imu_republisher_node = Node(
        package=pkg_name,
        executable='imu_republisher',
        name='imu_republisher_node',
        output='screen',
        parameters=[{'use_sim_time': use_sim_time}]
    )

    # 4. Node 2: GTSAM Fusion Node (Trái tim của hệ thống)
    # Lưu ý: Node này nhận /imu/data và /odom, xuất ra /gtsam/odometry
    gtsam_node = Node(
        package=pkg_name,
        executable='gtsam_node',
        name='gtsam_fusion_node',
        output='screen',
        parameters=[{'use_sim_time': use_sim_time}]
    )

    # 5. Node 3: Trajectory Logger (Ghi file txt)
    # Kỹ thuật Remap: Ép Node Logger lắng nghe topic của GTSAM 
    # thay vì lắng nghe topic mặc định của EKF.
    trajectory_logger_node = Node(
        package=pkg_name,
        executable='trajectory_logger',
        name='trajectory_logger_node',
        output='screen',
        parameters=[{'use_sim_time': use_sim_time}],
        # remappings=[
        #     ('/odometry/filtered', '/gtsam/odometry')
        remappings=[
            ('/odometry/filtered', '/gtsam/odometry')
        ]
    )

    # Trả về mô tả launch
    return LaunchDescription([
        use_sim_time_arg,
        imu_republisher_node,
        gtsam_node,
        trajectory_logger_node
    ])