import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node


def generate_launch_description():
    pkg_share = get_package_share_directory('mobile_manipulator')
    moveit_share = get_package_share_directory('mobile_manipulator_moveit_config')
    rviz_config = os.path.join(pkg_share, 'rviz', 'navigation_manipulation.rviz')

    sim_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_share, 'launch', 'sim_bringup.launch.py')
        )
    )

    nav_launch = TimerAction(
        period=9.0,
        actions=[
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                    os.path.join(pkg_share, 'launch', 'navigation.launch.py')
                )
            )
        ],
    )

    moveit_launch = TimerAction(
        period=11.0,
        actions=[
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                    os.path.join(moveit_share, 'launch', 'move_group.launch.py')
                )
            )
        ],
    )

    object_detector = TimerAction(
        period=10.0,
        actions=[
            Node(
                package='mobile_manipulator',
                executable='detect_object.py',
                output='screen',
                parameters=[{'use_sim_time': True}],
            )
        ],
    )

    rviz_node = TimerAction(
        period=12.0,
        actions=[
            Node(
                package='rviz2',
                executable='rviz2',
                arguments=['-d', rviz_config],
                parameters=[{'use_sim_time': True}],
                output='screen',
            )
        ],
    )

    return LaunchDescription([
        sim_launch,
        nav_launch,
        moveit_launch,
        object_detector,
        rviz_node,
    ])
