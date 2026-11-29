"""One launch for everything: Gazebo + Scout Mini, Fields2Cover planner,
path follower and a single, pre-configured RViz.

Change the field or the path from the command line, for example:
  ros2 launch f2c_scout_planner sim.launch.py field_length:=15.0 field_width:=8.0
  ros2 launch f2c_scout_planner sim.launch.py route_type:=boustrophedon
  ros2 launch f2c_scout_planner sim.launch.py swath_angle_deg:=90.0
  ros2 launch f2c_scout_planner sim.launch.py follow:=false     # plan only
  ros2 launch f2c_scout_planner sim.launch.py controller:=mppi   # or rpp, pure_pursuit
(Write numbers with a decimal point, e.g. 15.0, not 15.)
"""
import os
import sys

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

# name: (default, description)
FIELD_ARGS = {
    'field_x0':        ('1.0',   'Near corner of the field, x [m]'),
    'field_y0':        ('-5.0',  'Near corner of the field, y [m]'),
    'field_length':    ('20.0',  'Field size along x [m]'),
    'field_width':     ('10.0',  'Field size along y [m]'),
    'op_width':        ('1.0',   'Distance between passes, e.g. row spacing [m]'),
    'min_turn_radius': ('0.5',   'Tightest turn the robot makes [m]'),
    'headland_width':  ('2.0',   'Turning strip around the field edge [m]'),
    'swath_angle_deg': ('-1.0',  'Pass direction in degrees; -1 = automatic'),
}


def generate_launch_description():
    pkg = get_package_share_directory('f2c_scout_planner')
    scout_launch = os.path.join(get_package_share_directory('scout_gazebo_sim'),
                                'launch', 'scout_mini_empty_world.launch.py')

    args = [DeclareLaunchArgument(k, default_value=v[0], description=v[1])
            for k, v in FIELD_ARGS.items()]
    args += [
        DeclareLaunchArgument('route_type', default_value='snake',
                              description='snake | boustrophedon | spiral'),
        DeclareLaunchArgument('follow', default_value='true',
                              description='Drive the robot along the path'),
        DeclareLaunchArgument('max_speed', default_value='0.5',
                              description='Robot speed on the passes [m/s] (own follower)'),
        DeclareLaunchArgument('controller', default_value='pure_pursuit',
                              description='pure_pursuit (own) | rpp | mppi (Nav2)'),
        DeclareLaunchArgument('field_world', default_value='true',
                              description='true: draw the field and crops in Gazebo; false: empty world'),
        DeclareLaunchArgument('spawn_in_field', default_value='true',
                              description='true: robot starts in the headland, lined up with row 1'),
        DeclareLaunchArgument('crop_collision', default_value='false',
                              description='true: plants are solid (robot can hit them, LiDAR sees them)'),
    ]
    ctrl = LaunchConfiguration('controller')
    follow = LaunchConfiguration('follow')
    use_own = IfCondition(PythonExpression(
        ["'", follow, "' == 'true' and '", ctrl, "' == 'pure_pursuit'"]))
    use_nav2 = IfCondition(PythonExpression(
        ["'", follow, "' == 'true' and '", ctrl, "' in ('rpp', 'mppi')"]))

    # Gazebo + Scout Mini, without its own RViz. The world is generated from
    # the same field settings as the planner (see field_world.py).
    def start_gazebo(context):
        get = lambda k: LaunchConfiguration(k).perform(context)
        world = 'empty.world'
        if get('field_world').lower() == 'true':
            sys.path.insert(0, os.path.dirname(os.path.realpath(__file__)))
            from field_world import make_world
            xml, n = make_world(
                float(get('field_x0')), float(get('field_y0')),
                float(get('field_length')), float(get('field_width')),
                float(get('headland_width')), float(get('op_width')),
                swath_angle_deg=float(get('swath_angle_deg')),
                crop_collision=get('crop_collision').lower() == 'true')
            world = '/tmp/f2c_field.world'   # absolute path overrides the default folder
            with open(world, 'w') as f:
                f.write(xml)
            print(f'[sim.launch] Field world written to {world} ({n} plants)')
        # Where the robot appears. Default: inside the field, in the headland,
        # lined up with the first row (Fields2Cover's first pass starts at the
        # near corner of the crop area, half a row-spacing in, running along x).
        spawn = {'x_pose': '0.0', 'y_pose': '0.0', 'yaw_pose': '0.0'}
        ang = float(get('swath_angle_deg'))
        along_x = (float(get('field_length')) >= float(get('field_width'))) if ang < 0 \
            else abs(ang % 180.0) < 1e-3
        if get('spawn_in_field').lower() == 'true' and along_x:
            h = float(get('headland_width'))
            spawn['x_pose'] = str(float(get('field_x0')) + h * 0.25)
            spawn['y_pose'] = str(float(get('field_y0')) + h + float(get('op_width')) / 2.0)
            print(f"[sim.launch] Robot starts in the headland at "
                  f"({float(spawn['x_pose']):.2f}, {float(spawn['y_pose']):.2f}), lined up with row 1")
        return [IncludeLaunchDescription(
            PythonLaunchDescriptionSource(scout_launch),
            launch_arguments={'use_rviz': 'false', 'world_name': world, **spawn}.items())]

    gazebo = OpaqueFunction(function=start_gazebo)

    planner_params = {k: ParameterValue(LaunchConfiguration(k), value_type=float)
                      for k in FIELD_ARGS}
    planner_params.update({
        'frame_id': 'odom',
        'robot_width': 0.6,
        'route_type': LaunchConfiguration('route_type'),
    })
    planner = Node(package='f2c_scout_planner', executable='coverage_path_node',
                   output='screen', parameters=[planner_params])

    follower = Node(
        package='f2c_scout_planner', executable='path_follower.py',
        output='screen', condition=use_own,
        parameters=[{
            'odom_topic': '/scout_mini/odom',
            'cmd_vel_topic': '/scout_mini/cmd_vel',
            'lookahead': 0.6,
            'max_linear_vel': ParameterValue(LaunchConfiguration('max_speed'),
                                             value_type=float),
            'max_angular_vel': 1.2,
        }])

    # The robot's TF lives on /scout_mini/tf, so these two run in that namespace.
    tf_remaps = [('/tf', 'tf'), ('/tf_static', 'tf_static')]
    odom_tf = Node(package='f2c_scout_planner', executable='odom_tf_broadcaster.py',
                   namespace='scout_mini', remappings=tf_remaps,
                   parameters=[{'use_sim_time': True}])
    # Where the side camera sits on the robot (same numbers as side_camera.py,
    # which adds the camera to the robot model). Lets RViz place its images.
    sys.path.insert(0, os.path.dirname(os.path.realpath(__file__)))
    import side_camera as cam
    cam_tf = Node(
        package='tf2_ros', executable='static_transform_publisher',
        name='side_camera_tf', namespace='scout_mini', remappings=tf_remaps,
        arguments=['--x', str(cam.CAM_X), '--y', str(cam.CAM_Y), '--z', str(cam.CAM_Z),
                   '--roll', str(cam.CAM_ROLL), '--pitch', str(cam.CAM_PITCH),
                   '--yaw', str(cam.CAM_YAW),
                   '--frame-id', 'base_link', '--child-frame-id', 'side_camera_link'])
    # Image ("optical") frame convention: z forward, x right, y down.
    cam_optical_tf = Node(
        package='tf2_ros', executable='static_transform_publisher',
        name='side_camera_optical_tf', namespace='scout_mini', remappings=tf_remaps,
        arguments=['--roll', str(-1.5707963), '--yaw', str(-1.5707963),
                   '--frame-id', 'side_camera_link',
                   '--child-frame-id', 'side_camera_optical_frame'])

    rviz = Node(package='rviz2', executable='rviz2', namespace='scout_mini',
                arguments=['-d', os.path.join(pkg, 'rviz', 'coverage.rviz')],
                remappings=tf_remaps, parameters=[{'use_sim_time': True}])

    # --- Nav2 controller server (RPP or MPPI) -------------------------------
    nav2_remaps = [('/tf', '/scout_mini/tf'), ('/tf_static', '/scout_mini/tf_static'),
                   ('cmd_vel', '/scout_mini/cmd_vel'), ('odom', '/scout_mini/odom')]
    controller_server = Node(
        package='nav2_controller', executable='controller_server', output='screen',
        condition=use_nav2, remappings=nav2_remaps,
        parameters=[os.path.join(pkg, 'config', 'nav2_controllers.yaml')])
    lifecycle = Node(
        package='nav2_lifecycle_manager', executable='lifecycle_manager',
        name='lifecycle_manager_controller', output='screen', condition=use_nav2,
        parameters=[{'use_sim_time': True, 'autostart': True,
                     'node_names': ['controller_server']}])
    sender = Node(
        package='f2c_scout_planner', executable='nav2_path_sender.py',
        output='screen', condition=use_nav2,
        parameters=[{'controller_id': PythonExpression(["'", ctrl, "'.upper()"])}])

    # Drift measurement, the same for every controller.
    tracker = Node(
        package='f2c_scout_planner', executable='tracking_error.py', output='screen',
        condition=IfCondition(follow), parameters=[{'label': ctrl}])

    return LaunchDescription(args + [gazebo, planner, follower, odom_tf, cam_tf,
                                     cam_optical_tf, rviz,
                                     controller_server, lifecycle, sender, tracker])
