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
    
    # robot_move = IncludeLaunchDescription(
    #         PythonLaunchDescriptionSource(
    #             PathJoinSubstitution(
    #                 [FindPackageShare("robotcontrol"), "launch", "demo.launch.py"]
    #             )
    #         ),
    #     )
    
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
            "pointcloud.enable": "true",
            "rgb_camera.color_profile": "640x480x30",
            "depth_module.depth_profile": "640x480x30",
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

    # Ball detection and trajectory prediction.
    pinhole_detector = Node(
        package="robo_swat",
        executable="pindetector",
        name="pin_hole_camera",
        output="screen",
    )

    interceptor = Node(
            package="robo_swat",
            executable="interceptor",
            name="interceptor_node",
            parameters=[
                moveit_config.robot_description_semantic,
                PathJoinSubstitution([
                FindPackageShare('robo_swat'), 'config', 'camera_link_params.yaml']),
                PathJoinSubstitution(
                                        [
                                            FindPackageShare('robotcontrol'),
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

    # evaluator = Node(
    #     package="robo_swat",
    #     executable="evaluator",
    #     name="prediction_evaluator",
    #     output="screen",
    # )

    return LaunchDescription(
        [
            realsense,
            rviz_node,
            pinhole_detector,
            interceptor,
        ]
    )
