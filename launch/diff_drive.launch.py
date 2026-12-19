from launch import LaunchDescription
from launch_ros.actions import Node
from launch.substitutions import PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    return LaunchDescription([
        Node(
            package='pmsm_diff_drive',
            executable='diff_drive_odometry',
            name='pmsm_diff_drive_node',
            parameters=[PathJoinSubstitution([FindPackageShare('pmsm_diff_drive'), 'config', 'params.yaml'])],
            output='screen'
        ),
        Node(
            package='rviz2',
            executable='rviz2',
            name='rviz2',
            output='screen'
        )
    ])