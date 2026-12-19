"""
Part 2 - Monte Carlo localization (AMCL, KLD sampling) in the Cartographer map.

  ros2 launch exercise_3 amcl_bag.launch.py bag:=Messaufnahmen/rosbag2_2026_12_17-15_22_07 \
      map:=Results/cartographer_tuned_map.yaml params:=tuned

Nodes
  map_server (nav2_map_server)   provides the saved map on /map
  amcl (nav2_amcl)               particle filter, publishes map->odom, /amcl_pose, /particle_cloud
  lifecycle_manager              configures + activates map_server and amcl (nav2 lifecycle nodes)
  particle_logger, pose_logger   csv files for the plots (Results/<output_prefix>_*.csv)
  kidnapper (optional)           kidnapped robot / global localization at a given time
  global_costmap, local_costmap  (optional, costmap:=true) only for the visualization in RViz
  ros2 bag play --clock          /scan, /odom, /tf (odom->base_footprint), /tf_static

Launch arguments (name:=value)
  bag            bag folder
  map            map yaml (default Results/cartographer_tuned_map.yaml, run from the repo root)
  params         default | tuned | <file>.yaml   (config/amcl_<params>.yaml)
  initial_pose   true: start with the known pose initial_x/y/yaw (start of the bag in the map)
                 false: AMCL waits for a pose (RViz "2D Pose Estimate") or for mode:=global
  initial_x, initial_y, initial_yaw   default 0.032 0.0 0.0 (start pose found by Cartographer)
  mode           none | carry | initialpose | global   (see kidnapper_node.py)
                   carry:       robot carried away, odometry frozen from `at` for `duration` s
                   initialpose: wrong pose via /initialpose (like RViz "2D Pose Estimate")
                   global:      /reinitialize_global_localization at `at`
  at, duration   time [s] after the start of the bag, duration of the carrying [s]
  kidnap_x, kidnap_y, kidnap_yaw   wrong pose for mode:=initialpose
  costmap        default | tuned | false  (config/costmap_<costmap>.yaml)
  output_prefix  default Results/amcl_<params>
  shutdown       true: stop everything when the bag has finished (batch mode)
  rviz, rate     start RViz / playback rate
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, EmitEvent, ExecuteProcess, OpaqueFunction,
                            RegisterEventHandler, TimerAction)
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

PKG = get_package_share_directory('exercise_3')


def _arg(context, name):
    return LaunchConfiguration(name).perform(context)


def _config(name, kind):
    """'tuned' -> share/exercise_3/config/<kind>_tuned.yaml, a path stays a path."""
    if name.endswith('.yaml'):
        return os.path.abspath(os.path.expanduser(name))
    return os.path.join(PKG, 'config', f'{kind}_{name}.yaml')


def _setup(context):
    bag = _arg(context, 'bag')
    if not bag:
        raise RuntimeError('Please pass bag:=<path to bag folder>')
    params = _arg(context, 'params')
    prefix = _arg(context, 'output_prefix') or os.path.join(
        'Results', 'amcl_' + os.path.splitext(os.path.basename(params))[0].replace('amcl_', ''))
    prefix = os.path.abspath(os.path.expanduser(prefix))
    sim = {'use_sim_time': True}
    use_initial = _arg(context, 'initial_pose').lower() == 'true'
    amcl_overrides = {
        'use_sim_time': True,
        'set_initial_pose': use_initial,
        'initial_pose.x': float(_arg(context, 'initial_x')),
        'initial_pose.y': float(_arg(context, 'initial_y')),
        'initial_pose.yaw': float(_arg(context, 'initial_yaw')),
    }
    managed = ['map_server', 'amcl']

    actions = [
        Node(package='nav2_map_server', executable='map_server', name='map_server',
             output='screen',
             parameters=[sim, {'yaml_filename': os.path.abspath(
                 os.path.expanduser(_arg(context, 'map')))}]),
        Node(package='nav2_amcl', executable='amcl', name='amcl', output='screen',
             parameters=[_config(params, 'amcl'), amcl_overrides]),
        Node(package='exercise_3', executable='particle_logger', output='screen',
             parameters=[sim, {'output_prefix': prefix}]),
        Node(package='exercise_3', executable='pose_logger', output='screen',
             parameters=[sim, {'output_file': prefix + '_poses.csv'}]),
    ]

    mode = _arg(context, 'mode')
    if mode not in ('none', 'carry', 'initialpose', 'global'):
        raise RuntimeError(f'mode:={mode}? (none | carry | initialpose | global)')
    if mode != 'none':
        actions.append(Node(
            package='exercise_3', executable='kidnapper', output='screen',
            parameters=[sim, {'mode': mode, 'at': float(_arg(context, 'at')),
                              'duration': float(_arg(context, 'duration')),
                              'x': float(_arg(context, 'kidnap_x')),
                              'y': float(_arg(context, 'kidnap_y')),
                              'yaw': float(_arg(context, 'kidnap_yaw'))}]))

    costmap = _arg(context, 'costmap')
    if costmap.lower() != 'false':
        cm_file = _config(costmap, 'costmap')
        for name in ('global_costmap', 'local_costmap'):
            actions.append(Node(package='nav2_costmap_2d', executable='nav2_costmap_2d',
                                name=name, namespace=name, output='screen',
                                parameters=[cm_file, sim]))
            managed.append(f'{name}/{name}')

    actions.append(Node(package='nav2_lifecycle_manager', executable='lifecycle_manager',
                        name='lifecycle_manager_localization', output='screen',
                        parameters=[sim, {'autostart': True, 'node_names': managed,
                                          'bond_timeout': 0.0}]))

    play = ['ros2', 'bag', 'play', '-i', os.path.abspath(os.path.expanduser(bag)),
            '--clock', '--delay', '5', '--rate', _arg(context, 'rate')]
    if mode == 'carry':
        play += ['--remap', '/tf:=/tf_bag']     # kidnapper relays it with frozen odometry
    bag_play = ExecuteProcess(cmd=play, output='screen', name='bag_play')
    actions.append(bag_play)
    if _arg(context, 'shutdown').lower() == 'true':
        actions.append(RegisterEventHandler(OnProcessExit(
            target_action=bag_play,
            on_exit=[TimerAction(period=2.0, actions=[EmitEvent(event=Shutdown())])])))
    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('bag', default_value=''),
        DeclareLaunchArgument('map', default_value='Results/cartographer_tuned_map.yaml'),
        DeclareLaunchArgument('params', default_value='tuned'),
        DeclareLaunchArgument('initial_pose', default_value='true'),
        DeclareLaunchArgument('initial_x', default_value='0.032'),
        DeclareLaunchArgument('initial_y', default_value='0.0'),
        DeclareLaunchArgument('initial_yaw', default_value='0.0'),
        DeclareLaunchArgument('mode', default_value='none'),
        DeclareLaunchArgument('at', default_value='25.0'),
        DeclareLaunchArgument('duration', default_value='10.0'),
        DeclareLaunchArgument('kidnap_x', default_value='0.0'),
        DeclareLaunchArgument('kidnap_y', default_value='0.0'),
        DeclareLaunchArgument('kidnap_yaw', default_value='0.0'),
        DeclareLaunchArgument('costmap', default_value='false'),
        DeclareLaunchArgument('output_prefix', default_value=''),
        DeclareLaunchArgument('shutdown', default_value='false'),
        DeclareLaunchArgument('rviz', default_value='true'),
        DeclareLaunchArgument('rate', default_value='1.0'),

        Node(package='rviz2', executable='rviz2',
             arguments=['-d', os.path.join(PKG, 'rviz', 'amcl.rviz')],
             parameters=[{'use_sim_time': True}],
             condition=IfCondition(LaunchConfiguration('rviz'))),
        OpaqueFunction(function=_setup),
    ])
