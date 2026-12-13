from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, TimerAction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    source = LaunchConfiguration('source')
    view = LaunchConfiguration('view')

    return LaunchDescription([
        DeclareLaunchArgument('source', default_value='0',
                              description='Camera index (0) or path to a video file'),
        DeclareLaunchArgument('view', default_value='true',
                              description='Open rqt_image_view on the annotated image'),

        Node(package='face_detection', executable='image_publisher',
             name='image_publisher', output='screen',
             parameters=[{'source': source}]),

        Node(package='face_detection', executable='face_detector',
             name='face_detector', output='screen'),

        # Wait 3 s so DDS discovery finishes before the viewer subscribes
        TimerAction(period=3.0, actions=[
            Node(package='rqt_image_view', executable='rqt_image_view',
                 name='viewer', arguments=['/image_with_detection'],
                 condition=IfCondition(view)),
        ]),
    ])
