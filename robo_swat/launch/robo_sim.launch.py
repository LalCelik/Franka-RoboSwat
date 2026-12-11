from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.actions import GroupAction
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import AnyLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch.substitutions import PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.actions import SetParameter
from launch_ros.substitutions import FindPackageShare
from moveit_configs_utils import MoveItConfigsBuilder
from moveit_configs_utils.launches import generate_move_group_launch


def generate_launch_description():
    world_file = LaunchConfiguration('world_file')

    # Moveit config from example launch files
    moveit_config = MoveItConfigsBuilder(
        'fer',
        package_name='franka_fer_moveit_config',
    ).to_moveit_configs()

    # Starts Gazebo, the FER model, gz_ros2_control, robot_state_publisher,
    # joint-state broadcaster, arm controller, and gz bridges for projectiles
    simulation = IncludeLaunchDescription(
        AnyLaunchDescriptionSource(
            PathJoinSubstitution(
                [
                    FindPackageShare('robo_sim'),
                    'launch',
                    'swat_sim.launch.xml',
                ]
            )
        ),
        launch_arguments={
            'world_file': world_file,
            'world_name': 'swat',
            'use_rviz': 'false',
        }.items(),
    )

    # Example from move_group.launch.py in franka ws
    move_group_description = generate_move_group_launch(moveit_config)
    move_group_description = GroupAction(
        scoped=True,
        actions=[
            SetParameter(
                name='use_sim_time', value=True
            ),  # Everything in group has use_sim_time=True
            generate_move_group_launch(moveit_config),
        ],
    )

    moveit_rviz = Node(
        package='rviz2',
        executable='rviz2',
        output='screen',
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
            moveit_config.to_dict(),
            {'use_sim_time': True},
        ],
    )

    return LaunchDescription(
        [
            DeclareLaunchArgument(
                'world_file',
                default_value=PathJoinSubstitution(
                    [
                        FindPackageShare('robo_sim'),
                        'worlds',
                        'swat.world.sdf',
                    ]
                ),
                description='SDF world file.',
            ),
            simulation,
            move_group_description,
            moveit_rviz,
        ]
    )
