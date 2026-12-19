"""
Part 1 - build a 2D grid map with Cartographer from a recorded bag.

  ros2 launch exercise_3 cartographer_bag.launch.py \
      bag:=Messaufnahmen/rosbag2_2026_12_17-15_22_07 config:=tuned

What happens
  1. ros2 bag play --clock (all nodes use the bag time, use_sim_time)
  2. cartographer_node: local SLAM (scan matching) + pose graph (loop closure)
     cartographer_occupancy_grid_node: submaps -> /map (nav_msgs/OccupancyGrid)
  3. pose_logger: robot pose map->base_footprint + odom->base_footprint -> csv
  4. when the bag has finished (save_map:=true):
       /finish_trajectory  (final optimization of the pose graph)
       map_saver_cli       -> <output_prefix>_map.pgm / .yaml   (nav2_map_server)
       /write_state        -> <output_prefix>.pbstream
     RViz keeps running for the screenshot; stop with Ctrl+C (writes the csv).

The bag contains odom->base_footprint (turtlebot3_node) and the static
base_footprint->base_link->base_scan / imu_link, so the transform odom->base_scan
that Cartographer needs is complete (check: ros2 run tf2_ros tf2_echo odom base_scan).

Launch arguments (name:=value)
  bag            bag folder
  config         default | tuned | <file>.lua   (config/cartographer_<config>.lua)
  config_dir     directory of the lua files (default: share/exercise_3/config)
  resolution     resolution of the saved map [m/cell] (default 0.05)
  output_prefix  default Results/cartographer_<config>   (run from the repo root)
  save_map       true | false
  shutdown       true: stop everything after saving (batch mode, no RViz needed)
  rviz, rate     start RViz / playback rate
  scan_fix       true: Cartographer gets /scan_fixed from the scan_fix node (beam order and
                 stamp in Cartographer's convention, needed for num_subdivisions_per_laser_scan > 1)
  tf_filter      true: bag TF via tf_filter (only for bags that contain map->odom)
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


def _setup(context):
    bag = _arg(context, 'bag')
    if not bag:
        raise RuntimeError('Please pass bag:=<path to bag folder>')
    config = _arg(context, 'config')
    basename = config if config.endswith('.lua') else f'cartographer_{config}.lua'
    config_dir = _arg(context, 'config_dir') or os.path.join(PKG, 'config')
    prefix = _arg(context, 'output_prefix') or os.path.join(
        'Results', 'cartographer_' + os.path.splitext(basename)[0].replace('cartographer_', ''))
    prefix = os.path.abspath(os.path.expanduser(prefix))
    use_tf_filter = _arg(context, 'tf_filter').lower() == 'true'
    use_scan_fix = _arg(context, 'scan_fix').lower() == 'true'
    sim = {'use_sim_time': True}

    actions = [
        Node(package='cartographer_ros', executable='cartographer_node',
             name='cartographer_node', output='screen', parameters=[sim],
             arguments=['-configuration_directory', config_dir,
                        '-configuration_basename', basename],
             remappings=[('scan', '/scan_fixed' if use_scan_fix else '/scan')]),
        Node(package='cartographer_ros', executable='cartographer_occupancy_grid_node',
             name='cartographer_occupancy_grid_node', output='screen', parameters=[sim],
             arguments=['-resolution', _arg(context, 'resolution'),
                        '-publish_period_sec', '1.0']),
        Node(package='exercise_3', executable='pose_logger', output='screen',
             parameters=[sim, {'output_file': prefix + '_poses.csv'}]),
    ]
    if use_scan_fix:
        actions.append(Node(package='exercise_3', executable='scan_fix', output='screen',
                            parameters=[sim]))
    if use_tf_filter:
        actions.append(Node(package='exercise_3', executable='tf_filter', output='screen',
                            parameters=[sim]))

    play = ['ros2', 'bag', 'play', '-i', os.path.abspath(os.path.expanduser(bag)),
            '--clock', '--delay', '3', '--rate', _arg(context, 'rate')]
    if use_tf_filter:
        play += ['--remap', '/tf:=/tf_bag']
    bag_play = ExecuteProcess(cmd=play, output='screen', name='bag_play')
    actions.append(bag_play)

    after_bag = []
    if _arg(context, 'save_map').lower() == 'true':
        os.makedirs(os.path.dirname(prefix), exist_ok=True)
        save = (
            'set -e; sleep 1; '
            'timeout 30 ros2 service call /finish_trajectory '
            'cartographer_ros_msgs/srv/FinishTrajectory '
            '"{trajectory_id: 0}"; sleep 4; '
            f'timeout 30 ros2 run nav2_map_server map_saver_cli -f {prefix}_map '
            '--ros-args -p save_map_timeout:=10.0; '
            'timeout 30 ros2 service call /write_state cartographer_ros_msgs/srv/WriteState '
            f'"{{filename: \'{prefix}.pbstream\', include_unfinished_submaps: true}}"; '
            f'echo "map saved: {prefix}_map.yaml"')
        saver = ExecuteProcess(cmd=['bash', '-c', save], output='screen', name='save_map')
        after_bag.append(saver)
        if _arg(context, 'shutdown').lower() == 'true':
            actions.append(RegisterEventHandler(OnProcessExit(
                target_action=saver,
                on_exit=[TimerAction(period=1.0, actions=[EmitEvent(event=Shutdown())])])))
    elif _arg(context, 'shutdown').lower() == 'true':
        after_bag.append(TimerAction(period=2.0, actions=[EmitEvent(event=Shutdown())]))
    if after_bag:
        actions.append(RegisterEventHandler(OnProcessExit(target_action=bag_play,
                                                          on_exit=after_bag)))
    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('bag', default_value=''),
        DeclareLaunchArgument('config', default_value='tuned'),
        DeclareLaunchArgument('config_dir', default_value=''),
        DeclareLaunchArgument('resolution', default_value='0.05'),
        DeclareLaunchArgument('output_prefix', default_value=''),
        DeclareLaunchArgument('save_map', default_value='true'),
        DeclareLaunchArgument('shutdown', default_value='false'),
        DeclareLaunchArgument('rviz', default_value='true'),
        DeclareLaunchArgument('rate', default_value='1.0'),
        DeclareLaunchArgument('scan_fix', default_value='false'),
        DeclareLaunchArgument('tf_filter', default_value='false'),

        Node(package='rviz2', executable='rviz2',
             arguments=['-d', os.path.join(PKG, 'rviz', 'cartographer.rviz')],
             parameters=[{'use_sim_time': True}],
             condition=IfCondition(LaunchConfiguration('rviz'))),
        OpaqueFunction(function=_setup),
    ])
