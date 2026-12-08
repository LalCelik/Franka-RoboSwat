from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare
from launch_ros.actions import Node
from moveit_configs_utils import MoveItConfigsBuilder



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
            additional_env={'QT_QPA_PLATFORM':'xcb'},
    )

    return LaunchDescription(
        [
            realsense,
            rviz_node,
            swatter,
        ]
    )