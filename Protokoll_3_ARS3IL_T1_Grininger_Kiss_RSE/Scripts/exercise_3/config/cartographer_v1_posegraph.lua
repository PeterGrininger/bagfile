-- Variant 1 (ablation): default + submap / pose graph changes of cartographer_tuned.lua,
-- no motion compensation. Run with scan_fix:=false.
include "cartographer_default.lua"
TRAJECTORY_BUILDER_2D.submaps.num_range_data = 40
POSE_GRAPH.optimize_every_n_nodes = 20
POSE_GRAPH.constraint_builder.sampling_ratio = 1.0
return options
