"""Plan a Fields2Cover path and drive the Scout Mini along it.

Start Gazebo first:  ros2 launch scout_gazebo_sim scout_mini_empty_world.launch.py
"""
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
            'min_turn_radius': 0.5,   # skid-steer turns tightly -> clean U-turns
            'headland_width': 2.0,
        }],
    )
    follower = Node(
        package='f2c_scout_planner',
        executable='path_follower.py',
        output='screen',
        parameters=[{
            'odom_topic': '/scout_mini/odom',
            'cmd_vel_topic': '/scout_mini/cmd_vel',
            'lookahead': 0.6,
            'max_linear_vel': 0.5,
            'max_angular_vel': 1.2,
        }],
    )
    # Gives RViz an 'odom' frame to draw in (the follower itself needs no TF).
    odom_frame = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        arguments=['--frame-id', 'map', '--child-frame-id', 'odom'],
    )
    rviz = Node(package='rviz2', executable='rviz2', arguments=['-f', 'odom'])
    return LaunchDescription([odom_frame, planner, follower, rviz])
