-- Cartographer configuration for the bag of 17.12. (TurtleBot3 Burger, LDS-01)
-- Starting point: turtlebot3_cartographer/config/turtlebot3_lds_2d.lua
-- (copy in cartographer_default.lua). Every change is marked with "-- CHANGED".
-- Use together with the scan_fix node:
--   ros2 launch exercise_3 cartographer_bag.launch.py config:=tuned scan_fix:=true ...

include "map_builder.lua"
include "trajectory_builder.lua"

options = {
  map_builder = MAP_BUILDER,
  trajectory_builder = TRAJECTORY_BUILDER,
  map_frame = "map",
  tracking_frame = "imu_link",
  published_frame = "odom",          -- bag already contains odom->base_footprint
  odom_frame = "odom",
  provide_odom_frame = false,        -- ... so Cartographer only publishes map->odom
  publish_frame_projected_to_2d = true,
  use_odometry = true,               -- /odom as prior for the scan matcher
  use_nav_sat = false,
  use_landmarks = false,
  num_laser_scans = 1,
  num_multi_echo_laser_scans = 0,
  -- CHANGED 1 -> 10: the LDS-01 needs 0.2 s per revolution and the robot turns with
  -- up to 2.8 rad/s (32 deg per scan). Every tenth of the scan is transformed with the
  -- robot pose at its own time (motion compensation). Requires /scan_fixed (scan_fix
  -- node): beam order and header.stamp in the convention Cartographer expects.
  num_subdivisions_per_laser_scan = 10,
  num_point_clouds = 0,
  lookup_transform_timeout_sec = 0.2,
  submap_publish_period_sec = 0.3,
  pose_publish_period_sec = 5e-3,
  trajectory_publish_period_sec = 30e-3,
  rangefinder_sampling_ratio = 1.,
  odometry_sampling_ratio = 1.,
  fixed_frame_pose_sampling_ratio = 1.,
  imu_sampling_ratio = 1.,
  landmarks_sampling_ratio = 1.,
}

MAP_BUILDER.use_trajectory_builder_2d = true

-- CHANGED 1 -> 10: the 10 parts of one scan are put together again before scan
-- matching. Without this every 36 deg part would be matched on its own (worse than
-- no motion compensation at all).
TRAJECTORY_BUILDER_2D.num_accumulated_range_data = 10

TRAJECTORY_BUILDER_2D.min_range = 0.12
TRAJECTORY_BUILDER_2D.max_range = 3.5
TRAJECTORY_BUILDER_2D.missing_data_ray_length = 3.
-- NOT changed: use_imu_data = true would let the IMU predict the fast rotations, but
-- the /imu stamps in the bag are not monotonic (jumps back by ~1 ms) and Cartographer
-- aborts with "Check failed: ... Non-sorted data added to queue: '(0, imu)'".
-- The IMU heading is already contained in /odom (turtlebot3_node uses it for the yaw).
TRAJECTORY_BUILDER_2D.use_imu_data = false
TRAJECTORY_BUILDER_2D.use_online_correlative_scan_matching = true
TRAJECTORY_BUILDER_2D.motion_filter.max_angle_radians = math.rad(0.1)
-- CHANGED 90 -> 40: the whole bag has only 284 scans; smaller submaps give the
-- pose graph more submaps to close loops between
TRAJECTORY_BUILDER_2D.submaps.num_range_data = 40

-- CHANGED 90 -> 20: optimize the pose graph more often (default would run only 3x)
POSE_GRAPH.optimize_every_n_nodes = 20
-- CHANGED 0.3 -> 1.0: try every node for loop closure (short bag, cheap)
POSE_GRAPH.constraint_builder.sampling_ratio = 1.0
POSE_GRAPH.constraint_builder.min_score = 0.65
POSE_GRAPH.constraint_builder.global_localization_min_score = 0.7

return options
