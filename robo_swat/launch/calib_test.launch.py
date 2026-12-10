from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare
from moveit_configs_utils import MoveItConfigsBuilder


def generate_launch_description():
    moveit_config = MoveItConfigsBuilder(
        'fer', package_name='franka_fer_moveit_config'
    ).to_moveit_configs()

    return LaunchDescription(
        [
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
                package='robo_swat',
                executable='calibration_tester',
                parameters=[
                    moveit_config.robot_description_semantic,
                    PathJoinSubstitution(
                        [
                            FindPackageShare('robo_swat'),
                            'config',
                            'planning_scene.yaml',
                        ]
                    ),
                    PathJoinSubstitution(
                    [
                        FindPackageShare('robo_swat'),
                        'config',
                        'calib.yaml',
                    ]
                ),
                ],
            ),
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                    PathJoinSubstitution(
                        [FindPackageShare("realsense2_camera"), "launch", "rs_launch.py"]
                    )
                ),
                launch_arguments={
                    "enable_color": "true",
                    "enable_depth": "true",
                    "align_depth.enable": "true",
                    "enable_sync": "true",
                    "pointcloud.enable": "false",
                    "rgb_camera.color_profile": "848x480x60",
                    "depth_module.depth_profile": "848x480x60",
                }.items(),
            ),
            Node(
                package='apriltag_ros',
                executable='apriltag_node',
                remappings=[('image_rect','/camera/camera/color/image_raw'),('camera_info','/camera/camera/color/camera_info')],
                parameters=[PathJoinSubstitution([FindPackageShare('robo_swat'),'config','tags.yaml'])],
            ),
            # Node(
            #     package="robo_swat",
            #     executable="pindetector",
            #     name="pin_hole_camera",
            #     output="screen",
            # )
        ]
    )