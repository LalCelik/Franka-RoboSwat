from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():
    return LaunchDescription([
        # RGB Camera Node
        Node(
            package='v4l2_camera',
            executable='v4l2_camera_node',
            namespace='camera/rgb',
            name='rgb_camera',
            parameters=[{
                'video_device': '/dev/video6',
                'pixel_format': 'YUYV',
                'output_encoding': 'rgb8',
                # 'image_size': [640, 480],
                'camera_frame_id': 'camera_rgb_optical_frame'
            }],
            remappings=[
                ('image_raw', 'image_raw'),
                ('camera_info', 'camera_info')
            ]
        ),

        # Depth Camera Node
        Node(
            package='v4l2_camera',
            executable='v4l2_camera_node',
            namespace='camera/depth',
            name='depth_camera',
            parameters=[{
                'video_device': '/dev/video4',
                'pixel_format': 'GREY',      # Check v4l2-ctl; v4l2_camera supports YUYV, UYVY, GREY
                'output_encoding': 'mono8',  # Use mono16 if your driver/format supports 16-bit depth
                # 'image_size': [640, 480],
                'camera_frame_id': 'camera_depth_optical_frame'
            }],
            remappings=[
                ('image_raw', 'image_raw'),
                ('camera_info', 'camera_info')
            ]
        ),
        
        Node(
            package='rviz2',
            executable='rviz2',
            output='log',
        ),
    ])
