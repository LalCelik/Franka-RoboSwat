# Copyright (c) 2024 Franka Robotics GmbH
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
# http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchContext
from launch import LaunchDescription
from launch.actions import AppendEnvironmentVariable
from launch.actions import DeclareLaunchArgument
from launch.actions import IncludeLaunchDescription
from launch.actions import OpaqueFunction
from launch.actions import RegisterEventHandler
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
import xacro


def get_robot_description(context: LaunchContext, load_gripper, franka_hand):
    load_gripper_str = context.perform_substitution(load_gripper)
    franka_hand_str = context.perform_substitution(franka_hand)

    franka_xacro_file = os.path.join(
        get_package_share_directory('robo_sim'),
        'urdf',
        'fer_gz.xacro',
    )

    robot_description_config = xacro.process_file(
        franka_xacro_file,
        mappings={
            'hand': load_gripper_str,
            'ros2_control': 'false',
            'gazebo': 'true',
            'ee_id': franka_hand_str,
        },
    )

    robot_description = {'robot_description': robot_description_config.toxml()}

    robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        name='robot_state_publisher',
        output='both',
        parameters=[
            robot_description,
        ],
    )

    return [robot_state_publisher]


def prepare_launch_description():
    # Configure ROS nodes for launch
    load_gripper_name = 'load_gripper'
    franka_hand_name = 'franka_hand'

    load_gripper = LaunchConfiguration(load_gripper_name)
    franka_hand = LaunchConfiguration(franka_hand_name)
    world_file = LaunchConfiguration('world_file')
    use_rviz = LaunchConfiguration('use_rviz')

    load_gripper_launch_argument = DeclareLaunchArgument(
        load_gripper_name,
        default_value='true',
        description='true/false for activating the gripper',
    )
    franka_hand_launch_argument = DeclareLaunchArgument(
        franka_hand_name, default_value='franka_hand', description='Default value: franka_hand'
    )
    world_file_arg = DeclareLaunchArgument(
        'world_file',
        default_value=os.path.join(
            get_package_share_directory('robo_sim'),
            'worlds',
            'swat.world.sdf',
        ),
        description='Gazebo world SDF file',
    )
    use_rviz_arg = DeclareLaunchArgument(
        'use_rviz', default_value='true', description='Whether to launch RViz'
    )
    # Get robot description
    robot_state_publisher = OpaqueFunction(
        function=get_robot_description, args=[load_gripper, franka_hand]
    )

    # Gazebo Sim
    pkg_ros_gz_sim = get_package_share_directory('ros_gz_sim')
    gazebo_world = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(pkg_ros_gz_sim, 'launch', 'gz_sim.launch.py')),
        launch_arguments={
            'gz_args': [world_file, ' -r'],
        }.items(),
    )

    # Bridge gazebo time to ROS
    gz_bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        arguments=[
            '/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock',
        ],
        output='screen',
    )

    # Spawn
    spawn = Node(
        package='ros_gz_sim',
        executable='create',
        arguments=['-topic', '/robot_description'],
        output='screen',
    )

    # Fix for rviz fixed frame bug?
    base_frame = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        name='base_frame_publisher',
        arguments=[
            '--x',
            '0',
            '--y',
            '0',
            '--z',
            '0',
            '--roll',
            '0',
            '--pitch',
            '0',
            '--yaw',
            '0',
            '--frame-id',
            'world',
            '--child-frame-id',
            'base',
        ],
        output='screen',
    )

    # Visualize in RViz
    rviz_file = os.path.join(
        get_package_share_directory('franka_description'), 'rviz', 'visualize_franka.rviz'
    )
    rviz = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        arguments=['--display-config', rviz_file, '-f', 'world'],
        condition=IfCondition(use_rviz),
    )

    # Gazebo controllers
    controller_config = os.path.join(
        get_package_share_directory('robo_sim'),
        'config',
        'fer_controllers.yaml',
    )

    joint_state_broadcaster_spawner = Node(
        package='controller_manager',
        executable='spawner',
        arguments=[
            'joint_state_broadcaster',
            '--controller-manager',
            '/controller_manager',
            '--controller-manager-timeout',
            '60',
            '--param-file',
            controller_config,
        ],
        output='screen',
    )

    arm_controller_spawner = Node(
        package='controller_manager',
        executable='spawner',
        arguments=[
            'fer_arm_controller',
            '--controller-manager',
            '/controller_manager',
            '--controller-manager-timeout',
            '60',
            '--param-file',
            controller_config,
        ],
        output='screen',
    )

    gripper_controller_spawner = Node(
        package='controller_manager',
        executable='spawner',
        arguments=[
            'fer_gripper',
            '--controller-manager',
            '/controller_manager',
            '--controller-manager-timeout',
            '60',
            '--param-file',
            controller_config,
        ],
        output='screen',
    )

    start_gripper_controller = RegisterEventHandler(
        OnProcessExit(
            target_action=arm_controller_spawner,
            on_exit=[gripper_controller_spawner],
        )
    )

    start_arm_controller = RegisterEventHandler(
        OnProcessExit(
            target_action=joint_state_broadcaster_spawner,
            on_exit=[arm_controller_spawner, start_gripper_controller],
        )
    )

    start_controllers = RegisterEventHandler(
        OnProcessExit(
            target_action=spawn,
            on_exit=[
                joint_state_broadcaster_spawner,
                start_arm_controller,
            ],
        )
    )

    return LaunchDescription(
        [
            load_gripper_launch_argument,
            franka_hand_launch_argument,
            world_file_arg,
            use_rviz_arg,
            gazebo_world,
            robot_state_publisher,
            base_frame,
            rviz,
            gz_bridge,
            spawn,
            start_controllers,
        ]
    )


def generate_launch_description():
    launch_description = prepare_launch_description()

    set_env_vars_resources = AppendEnvironmentVariable(
        'GZ_SIM_RESOURCE_PATH',
        os.path.join(os.path.dirname(get_package_share_directory('franka_description'))),
    )

    launch_description.entities.insert(
        0, set_env_vars_resources
    )  # Add env var to beginning so meshes can be found

    return launch_description
