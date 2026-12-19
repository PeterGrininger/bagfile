-- Variant 2 (ablation): default + motion compensation with the RAW /scan
-- (beam order / stamp of the LDS-01 driver). Run with scan_fix:=false.
include "cartographer_default.lua"
options.num_subdivisions_per_laser_scan = 10
TRAJECTORY_BUILDER_2D.num_accumulated_range_data = 10
return options
