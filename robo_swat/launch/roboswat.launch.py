from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare
from launch_ros.actions import Node


def generate_launch_description():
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
            # "rgb_camera.color_profile": "640x480x60",
            # "depth_module.depth_profile": "640x480x60",
        }.items(),
    )

    # rviz
    rviz = Node(
        package="rviz2",
        executable="rviz2",
        output="log",
        
    )

    return LaunchDescription(
        [
            realsense,
            rviz,
        ]
    )
