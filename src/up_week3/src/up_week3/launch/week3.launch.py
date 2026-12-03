import os

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, ExecuteProcess,
                            OpaqueFunction, TimerAction)
from launch_ros.actions import Node


def load_metadata(share):
    path = os.path.join(share, 'config', 'maze_metadata.yaml')
    with open(path) as handle:
        return yaml.safe_load(handle)


def launch_setup(context, *args, **kwargs):
    share = get_package_share_directory('up_week3')
    config = context.launch_configurations

    def text(name, default):
        value = config.get(name, '')
        return value if value not in ('', 'None') else default

    maze = text('maze', 'a').lower()
    lighting = text('lighting', 'normal').lower()
    if maze not in ('a', 'b'):
        raise RuntimeError(f'maze must be a or b, got {maze!r}')
    if lighting not in ('normal', 'dim'):
        raise RuntimeError(f'lighting must be normal or dim, got {lighting!r}')

    metadata = load_metadata(share)[maze]
    suffix = '_dim' if lighting == 'dim' else ''
    world = os.path.join(share, 'worlds', f'maze_{maze}{suffix}.sdf')
    model = os.path.join(share, 'models', 'auv', 'model.sdf')
    urdf = os.path.join(share, 'models', 'auv.urdf')

    def number(name, default):
        try:
            return float(text(name, default))
        except ValueError as exc:
            raise RuntimeError(f'{name} must be a number, got '
                               f'{text(name, default)!r}') from exc

    x = number('x', metadata['start_bay_center'][0])
    y = number('y', metadata['start_bay_center'][1])
    yaw = number('yaw', 0.0)
    gui = text('gui', 'true').lower() in ('1', 'true')
    previous = text('previous_package', 'up_week2')
    record = text('record', 'true').lower() in ('1', 'true')
    output_dir = os.path.expanduser(text('output_dir',
                                         '~/up_week3_runs'))

    detector_params = 'red_detector_dim.yaml' if lighting == 'dim' \
        else 'red_detector.yaml'

    gazebo_cmd = ['ign', 'gazebo', '-r', world]
    if not gui:
        gazebo_cmd.extend(['-s', '--headless-rendering'])

    bridge_args = [
        '/camera/image_raw@sensor_msgs/msg/Image[ignition.msgs.Image',
        '/sensors/scan@sensor_msgs/msg/LaserScan[ignition.msgs.LaserScan',
        '/sensors/imu@sensor_msgs/msg/Imu[ignition.msgs.IMU',
        '/sensors/contact@ros_gz_interfaces/msg/Contacts'
        '[ignition.msgs.Contacts',
        '/model/auv/cmd_vel@geometry_msgs/msg/Twist]ignition.msgs.Twist',
        '/evaluation/ground_truth@nav_msgs/msg/Odometry[ignition.msgs.Odometry',
        '/world/default/clock@rosgraph_msgs/msg/Clock[ignition.msgs.Clock',
    ]

    spawn = ExecuteProcess(
        cmd=['ros2', 'run', 'ros_ign_gazebo', 'create',
             '-world', 'default', '-file', model, '-name', 'auv',
             '-x', f'{x:.3f}', '-y', f'{y:.3f}', '-z', '0.90',
             '-Y', f'{yaw:.3f}'],
        output='screen')

    with open(urdf) as handle:
        robot_description = handle.read()

    actions = [
        ExecuteProcess(cmd=gazebo_cmd, additional_env={'LP_NUM_THREADS': '2'}, output='screen'),
        Node(package='ros_ign_bridge', executable='parameter_bridge',
            arguments=bridge_args,
            remappings=[('/world/default/clock', '/clock')],
            output='screen'),
        TimerAction(period=8.0, actions=[spawn]),
        Node(package='robot_state_publisher', executable='robot_state_publisher',
             parameters=[{'robot_description': robot_description,
                          'use_sim_time': True}], output='screen'),

        # ---- week 1 / week 2 nodes, executed from their own package --------
        Node(package='up_week1', executable='heartbeat_publisher',
             output='screen', parameters=[{'use_sim_time': True}]),
        Node(package='up_week1', executable='heartbeat_subscriber',
             output='screen', parameters=[{'use_sim_time': True}]),
        Node(package='up_week1', executable='camera_monitor',
             output='screen', parameters=[{'use_sim_time': True}]),
        Node(package=previous, executable='red_target_detector',
             additional_env={'OPENCV_FOR_THREADS_NUM': '1'},
             output='screen', parameters=[
                 os.path.join(share, 'config', detector_params),
                 {'use_sim_time': True}]),

        # ---- week 3 ---------------------------------------------------------
        TimerAction(period=8.0, actions=[
            Node(package='up_week3', executable='odom_source',
                 output='screen', parameters=[
                     os.path.join(share, 'config', 'odom_source.yaml'),
                     {'use_sim_time': True, 'start_x': x, 'start_y': y,
                      'start_yaw': yaw}]),
            Node(package='up_week3', executable='state_estimator',
                 output='screen', parameters=[
                     os.path.join(share, 'config', 'estimator.yaml'),
                     {'use_sim_time': True, 'initial_x': x, 'initial_y': y,
                      'initial_yaw': yaw}]),
            Node(package='up_week3', executable='maze_explorer',
                 additional_env={'OPENCV_FOR_THREADS_NUM': '1'},
                 output='screen', parameters=[
                     os.path.join(share, 'config', 'controller.yaml'),
                     {'use_sim_time': True}]),
        ]),
    ]

    if record:
        actions.append(TimerAction(period=8.0, actions=[
            Node(package='up_week3', executable='mission_evaluator',
                 output='screen', parameters=[{
                     'use_sim_time': True,
                     'run_name': f'maze{maze}_{lighting}_'
                                 f'x{x:.1f}_y{y:.1f}',
                     'maze': maze,
                     'lighting': lighting,
                     'start_x': x, 'start_y': y, 'start_yaw': yaw,
                     'output_dir': output_dir,
                     'target_x': metadata['target_panel_pose'][0],
                     'target_y': metadata['target_panel_pose'][1],
                     'target_yaw': metadata['target_panel_pose'][2],
                 }])]))
    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('maze', default_value='a', choices=['a', 'b']),
        DeclareLaunchArgument('lighting', default_value='normal', choices=['normal', 'dim']),
        DeclareLaunchArgument('x', default_value='', description='Spawn x in metres'),
        DeclareLaunchArgument('y', default_value='', description='Spawn y in metres'),
        DeclareLaunchArgument('yaw', default_value='0.0', description='Spawn heading in radians'),
        DeclareLaunchArgument('gui', default_value='true', choices=['true', 'false']),
        DeclareLaunchArgument('record', default_value='true', choices=['true', 'false']),
        DeclareLaunchArgument('previous_package', default_value='up_week2'),
        DeclareLaunchArgument('output_dir', default_value=os.path.expanduser('~/up_week3_runs')),
        OpaqueFunction(function=launch_setup),
    ])
