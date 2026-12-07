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

#change serial_no for second camera
#our realsense is 243222072874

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
                name='calib_cam1',
                parameters=[{'cam':'cam1'}],
            ),
            Node(
                package='robo_swat',
                executable='calibration_tester',
                name='calib_cam2',
                parameters=[{'cam':'cam2'}],
            ),
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                    PathJoinSubstitution(
                        [FindPackageShare("realsense2_camera"), "launch", "rs_launch.py"]
                    )
                ),
                launch_arguments={
                    "camera_name": "cam2",
                    "camera_namespace": "cam2",
                    "serial_no": "_938422072082",
                    "enable_color": "true",
                    "enable_depth": "true",
                    "align_depth.enable": "true",
                    "enable_sync": "true",
                    "pointcloud.enable": "true",
                    "rgb_camera.color_profile": "640x480x30",
                    "depth_module.depth_profile": "640x480x30",
                }.items(),
            ),
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                    PathJoinSubstitution(
                        [FindPackageShare("realsense2_camera"), "launch", "rs_launch.py"]
                    )
                ),
                launch_arguments={
                    "camera_name": "cam1",
                    "camera_namespace": "cam1",
                    "serial_no": "_243222072874",
                    "enable_color": "true",
                    "enable_depth": "true",
                    "align_depth.enable": "true",
                    "enable_sync": "true",
                    "pointcloud.enable": "true",
                    "rgb_camera.color_profile": "640x480x30",
                    "depth_module.depth_profile": "640x480x30",
                }.items(),
            ),
            Node(
                package='apriltag_ros',
                executable='apriltag_node',
                name='apriltag_cam1',
                remappings=[('image_rect','/cam1/cam1/color/image_raw'),('camera_info','/cam1/cam1/color/camera_info'),('detections','/cam1/detections')],
                parameters=[PathJoinSubstitution([FindPackageShare('robo_swat'),'config','tags.yaml']),{'tag.frames':['tag_0_cam1', 'tag_1_cam1']}],
            ),
            Node(
                package='apriltag_ros',
                executable='apriltag_node',
                name='apriltag_cam2',
                remappings=[('image_rect','/cam2/cam2/color/image_raw'),('camera_info','/cam2/cam2/color/camera_info'),('detections','/cam2/detections')],
                parameters=[PathJoinSubstitution([FindPackageShare('robo_swat'),'config','tags.yaml']),{'tag.frames':['tag_0_cam2', 'tag_1_cam2']}],
            ),
            # Node(
            #     package="robo_swat",
            #     executable="pindetector",
            #     name="pin_hole_camera",
            #     output="screen",
            # )
        ]
    )