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

    realsense_cam2 = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution(
                [FindPackageShare("realsense2_camera"), "launch", "rs_launch.py"]
            )
        ),
        launch_arguments={
            "camera_name": "cam2",
            "camera_namespace": "cam2",
            "serial_no": "_938422073508",
            "enable_color": "true",
            "enable_depth": "true",
            "align_depth.enable": "true",
            "enable_sync": "true",
            "pointcloud.enable": "false",
            "rgb_camera.color_profile": "640x480x15",
            "depth_module.depth_profile": "640x480x15",
        }.items(),
    )

    realsense_cam1 = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution(
                [FindPackageShare("realsense2_camera"), "launch", "rs_launch.py"]
            )
        ),
        launch_arguments={
            "camera_name": "cam1",
            "camera_namespace": "cam1",
            "serial_no": "_832112070262",
            "enable_color": "true",
            "enable_depth": "true",
            "align_depth.enable": "true",
            "enable_sync": "true",
            "pointcloud.enable": "true",
            "rgb_camera.color_profile": "848x480x60",
            "depth_module.depth_profile": "848x480x60",
        }.items(),
    )

    calib_cam1 = Node(
        package='robo_swat',
        executable='calibration_tester',
        name='calib_cam1',
        parameters=[{'cam':'cam1'}],
    )

    calib_cam2 = Node(
        package='robo_swat',
        executable='calibration_tester',
        name='calib_cam2',
        parameters=[{'cam':'cam2'}],
    )

    apriltag_cam1 = Node(
        package='apriltag_ros',
        executable='apriltag_node',
        name='apriltag_cam1',
        remappings=[('image_rect','/cam1/cam1/color/image_raw'),('camera_info','/cam1/cam1/color/camera_info'),('detections','/cam1/detections')],
        parameters=[PathJoinSubstitution([FindPackageShare('robo_swat'),'config','tags.yaml']),{'tag.frames':['tag_0_cam1', 'tag_1_cam1']}],
    )

    apriltag_cam2 = Node(
        package='apriltag_ros',
        executable='apriltag_node',
        name='apriltag_cam2',
        remappings=[('image_rect','/cam2/cam2/color/image_raw'),('camera_info','/cam2/cam2/color/camera_info'),('detections','/cam2/detections')],
        parameters=[PathJoinSubstitution([FindPackageShare('robo_swat'),'config','tags.yaml']),{'tag.frames':['tag_0_cam2', 'tag_1_cam2']}],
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
            realsense_cam2,
            realsense_cam1,
            calib_cam1,
            calib_cam2,
            apriltag_cam1,
            apriltag_cam2,
            rviz_node,
            swatter,
            servo_node
        ]
    )