from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare
from launch_ros.actions import Node


def generate_launch_description():
    robot_move = IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                PathJoinSubstitution(
                    [FindPackageShare("robotcontrol"), "launch", "demo.launch.py"]
                )
            ),
        )
    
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

    # rviz
    # rviz = Node(
    #     package="rviz2",
    #     executable="rviz2",
    #     output="log",
        
    # )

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
            parameters=[PathJoinSubstitution([
                FindPackageShare('robo_swat'), 'config', 'camera_link_params.yaml'])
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
            robot_move,
            realsense,
            pinhole_detector,
            interceptor,
        ]
    )
