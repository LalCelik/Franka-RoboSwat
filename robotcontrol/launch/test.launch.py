from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch.substitutions import PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare
from moveit_configs_utils import MoveItConfigsBuilder


def generate_launch_description():
    """Launch RViz and the pick node."""
    moveit_config = MoveItConfigsBuilder(
        'fer', package_name='franka_fer_moveit_config'
    ).to_moveit_configs()

    run_pick = LaunchConfiguration('demo')

    return LaunchDescription(
        [
            DeclareLaunchArgument(
                'demo',
                default_value='true',
                description='Start the pick node if true',
            ),
            Node(
                package='rviz2',
                executable='rviz2',
                output='log',
                arguments=[
                    '-d',
                    PathJoinSubstitution(
                        [
                            FindPackageShare('franka_fer_moveit_config'),
                            'config',
                            'moveit.rviz',
                        ]
                    ),
                ],
                parameters=[
                    moveit_config.planning_pipelines,
                    moveit_config.robot_description_kinematics,
                ],
            ),
            Node(
                package='robotcontrol',
                executable='pick',
                condition=IfCondition(run_pick),
                parameters=[
                    moveit_config.robot_description_semantic,
                    PathJoinSubstitution(
                        [
                            FindPackageShare('robotcontrol'),
                            'config',
                            'configurations.yaml',
                        ]
                    ),
                    PathJoinSubstitution(
                        [
                            FindPackageShare('robotcontrol'),
                            'config',
                            'planning_scene.yaml',
                        ]
                    ),
                ],
            ),
        ]
    )
