from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare
from launch_ros.actions import Node
from moveit_configs_utils import MoveItConfigsBuilder
import os
import yaml
from ament_index_python.packages import get_package_share_directory


def generate_launch_description():
    moveit_config = MoveItConfigsBuilder(
            'fer', package_name='franka_fer_moveit_config'
        ).to_moveit_configs()
    
    realsense = IncludeLaunchDescription(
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
    )

    rviz_node = Node(
                    package='rviz2',
                    executable='rviz2',
                    output='log',
                    arguments=[
                        '-d',
                        PathJoinSubstitution(
                            [
                                FindPackageShare('robo_swat'),
                                'config',
                                'moveit.rviz',
                            ]
                        ),
                    ],
                    parameters=[
                        moveit_config.planning_pipelines,
                        moveit_config.robot_description_kinematics,
                    ],
                )

    swatter = Node(
            package="robo_swat",
            executable="swatter",
            name="swatter",
            parameters=[
                moveit_config.robot_description_semantic,
                PathJoinSubstitution([
                FindPackageShare('robo_swat'), 'config', 'camera_link_params.yaml']),
                PathJoinSubstitution(
                                        [
                                            FindPackageShare('robo_swat'),
                                            'config',
                                            'planning_scene.yaml',
                                        ]
                                    ),
                PathJoinSubstitution(
                                        [
                                            FindPackageShare('robotcontrol'),
                                            'config',
                                            'configurations.yaml',
                                        ]
                                    ),
            ],
            output="screen",
    )

    apriltag = Node(
        package='apriltag_ros',
        executable='apriltag_node',
        remappings=[('image_rect','/camera/camera/color/image_raw'),('camera_info','/camera/camera/color/camera_info')],
        parameters=[PathJoinSubstitution([FindPackageShare('robo_swat'),'config','tags.yaml'])],
    )

    with open(os.path.join(get_package_share_directory('robo_swat'), 'config', 'servo.yaml')) as f:
        servo_yaml = yaml.safe_load(f)
            
    # with open(PathJoinSubstitution([FindPackageShare('robo_swat'), 'config', 'servo.yaml'])) as f:
    #     servo_yaml = yaml.safe_load(f)

    servo_node = Node(
        package='moveit_servo',
        executable='servo_node',
        output='screen',
        parameters=[
            {'moveit_servo': servo_yaml},
            moveit_config.robot_description,
            moveit_config.robot_description_semantic,
            moveit_config.robot_description_kinematics,
            moveit_config.joint_limits,
        ],
    )

    return LaunchDescription(
        [
            realsense,
            rviz_node,
            swatter,
            servo_node,
            apriltag,
        ]
    )
