import os

from launch import LaunchDescription
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory


def generate_launch_description():
    pkg_share = get_package_share_directory('bumperbot_turbompc')

    config_file = os.path.join(
        pkg_share,
        'config',
        'turbompc_node.yaml'
    )

    turbompc_node = Node(
        package='bumperbot_turbompc',
        executable='turbompc_node',
        name='turbompc_node',
        output='screen',
        parameters=[config_file]
    )

    return LaunchDescription([
        turbompc_node
    ])