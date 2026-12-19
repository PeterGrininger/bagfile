-- Variant 3 (ablation): default + motion compensation with /scan_fixed.
-- Run with scan_fix:=true. (cartographer_tuned.lua = variant 3 + variant 1)
include "cartographer_default.lua"
options.num_subdivisions_per_laser_scan = 10
TRAJECTORY_BUILDER_2D.num_accumulated_range_data = 10
return options
