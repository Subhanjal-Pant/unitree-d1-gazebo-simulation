from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    planner = Node(
        package='f2c_scout_planner',
        executable='coverage_path_node',
        output='screen',
        parameters=[{
            'frame_id': 'odom',
            'field_x0': 1.0,
            'field_y0': -5.0,
            'field_length': 20.0,
            'field_width': 10.0,
            'robot_width': 0.6,
            'op_width': 1.0,
            'min_turn_radius': 0.5,
            'headland_width': 2.0,
        }],
    )
    rviz = Node(package='rviz2', executable='rviz2', arguments=['-f', 'odom'])
    return LaunchDescription([planner, rviz])
