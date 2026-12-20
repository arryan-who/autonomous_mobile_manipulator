import os
import yaml
import xacro
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node


def load_yaml(package_name, file_path):
    full_path = os.path.join(get_package_share_directory(package_name), file_path)
    with open(full_path, 'r') as f:
        return yaml.safe_load(f)


def generate_launch_description():
    desc_share = get_package_share_directory('mobile_manipulator')
    moveit_share = get_package_share_directory('mobile_manipulator_moveit_config')

    robot_description = {
        'robot_description': xacro.process_file(
            os.path.join(desc_share, 'urdf', 'robot.urdf.xacro')
        ).toxml()
    }

    with open(os.path.join(moveit_share, 'config', 'mobile_manipulator.srdf'), 'r') as f:
        robot_description_semantic = {'robot_description_semantic': f.read()}

    kinematics_yaml = {
        'robot_description_kinematics': load_yaml(
            'mobile_manipulator_moveit_config', 'config/kinematics.yaml'
        )
    }

    joint_limits_yaml = {
        'robot_description_planning': load_yaml(
            'mobile_manipulator_moveit_config', 'config/joint_limits.yaml'
        )
    }

    ompl_planning_yaml = {
        'ompl': load_yaml(
            'mobile_manipulator_moveit_config', 'config/ompl_planning.yaml'
        )
    }

    moveit_controllers = load_yaml(
        'mobile_manipulator_moveit_config', 'config/moveit_controllers.yaml'
    )

    trajectory_execution = {
        'moveit_manage_controllers': True,
        'trajectory_execution.allowed_execution_duration_scaling': 1.5,
        'trajectory_execution.allowed_goal_duration_margin': 1.0,
        'trajectory_execution.allowed_start_tolerance': 0.05,
    }

    planning_scene_monitor = {
        'publish_planning_scene': True,
        'publish_geometry_updates': True,
        'publish_state_updates': True,
        'publish_transforms_updates': True,
    }

    move_group_node = Node(
        package='moveit_ros_move_group',
        executable='move_group',
        output='screen',
        parameters=[
            robot_description,
            robot_description_semantic,
            kinematics_yaml,
            joint_limits_yaml,
            ompl_planning_yaml,
            moveit_controllers,
            trajectory_execution,
            planning_scene_monitor,
            {'publish_robot_description_semantic': True},
            {'use_sim_time': True},
            {'planning_pipelines': ['ompl']},
        ],
    )

    return LaunchDescription([move_group_node])
