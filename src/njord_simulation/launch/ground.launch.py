from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('foxglove_port', default_value='8765'),
        Node(
            package='foxglove_bridge',
            executable='foxglove_bridge',
            name='foxglove_bridge',
            output='screen',
            parameters=[{'port': LaunchConfiguration('foxglove_port')}],
        ),
        Node(
            package='tf_frame_arrow_publisher',
            executable='full_path_publisher',
            name='actual_route_publisher',
            output='screen',
            parameters=[{
                'marker_topic': '/actual_path_marker',
                'parent_frame': 'odom',
                'child_frame': 'base_link',
            }],
        ),
        Node(
            package='tf_frame_arrow_publisher',
            executable='planned_path_marker_publisher',
            name='planned_route_publisher',
            output='screen',
            parameters=[{
                'path_topic': '/planned_path_pruned',
                'marker_topic': '/planned_path_marker',
            }],
        ),
    ])
