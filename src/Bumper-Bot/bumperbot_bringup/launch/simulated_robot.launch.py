import os
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, DeclareLaunchArgument
from launch.conditions import IfCondition, UnlessCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory


def generate_launch_description():
    use_slam = LaunchConfiguration("use_slam")

    use_gtsam = LaunchConfiguration("use_gtsam")
    gtsam_config = LaunchConfiguration("gtsam_config")
    world_name = LaunchConfiguration("world_name")

    use_slam_arg = DeclareLaunchArgument(
        "use_slam",
        default_value="false"
    )

    use_gtsam_arg = DeclareLaunchArgument(
    "use_gtsam",
    default_value="true"
    )

    gtsam_config_arg = DeclareLaunchArgument(
        "gtsam_config",
        default_value=os.path.join(
            get_package_share_directory("bumperobot_localization_cus"),
            "config",
            "gtsam_online_mapping.yaml"
        )
    )

    world_name_arg = DeclareLaunchArgument(
        "world_name",
        default_value="empty"
    )


    gazebo = IncludeLaunchDescription(
        os.path.join(
            get_package_share_directory("bumperbot_description"),
            "launch",
            "gazebo.launch.py"
        ),
        launch_arguments={
            "world_name": world_name
        }.items()
    )
    
    controller = IncludeLaunchDescription(
        os.path.join(
            get_package_share_directory("bumperbot_controller"),
            "launch",
            "controller.launch.py"
        ),
        launch_arguments={
            "use_simple_controller": "False",
            "use_python": "False"
        }.items(),
    )
    
    joystick = IncludeLaunchDescription(
        os.path.join(
            get_package_share_directory("bumperbot_controller"),
            "launch",
            "joystick_teleop.launch.py"
        ),
        launch_arguments={
            "use_sim_time": "True"
        }.items()
    )

     # THÊM ĐOẠN NÀY VÀO TRƯỚC BIẾN 'slam'
    gtsam_local = IncludeLaunchDescription(
        os.path.join(
            get_package_share_directory("bumperobot_localization_cus"),
            "launch",
            "gtsam_localization.launch.py"
        ),
        launch_arguments={
            "use_sim_time": "true",
            "gtsam_config": gtsam_config
        }.items(),
        condition=IfCondition(use_gtsam)
    )

    localization = IncludeLaunchDescription(
        os.path.join(
            get_package_share_directory("bumperobot_localization_cus"),
            "launch",
            # "global_localization.launch.py"
            "gtsam_global_localization.launch.py"
        ),
        condition=UnlessCondition(use_slam)
    )


    slam = IncludeLaunchDescription(
        os.path.join(
            get_package_share_directory("bumperbot_mapping"),
            "launch",
            "slam.launch.py"
        ),
        condition=IfCondition(use_slam)
    )

    navigation = IncludeLaunchDescription(
        os.path.join(
            get_package_share_directory("bumperbot_navigation"),
            "launch",
            "navigation.launch.py"
        ),
    )

    rviz = Node(
        package="rviz2",
        executable="rviz2",
        arguments=["-d", os.path.join(
                get_package_share_directory("nav2_bringup"),
                "rviz",
                "nav2_default_view.rviz"
            )
        ],
        output="screen",
        parameters=[{"use_sim_time": True}]
    )
    
    return LaunchDescription([
        use_slam_arg,
        use_gtsam_arg,
        gtsam_config_arg,
        world_name_arg,
        gazebo,
        controller,
        joystick,
        gtsam_local,
        localization,
        slam,
        navigation,
        rviz,
    ])