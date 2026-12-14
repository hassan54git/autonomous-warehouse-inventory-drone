include "a1_imu_localization.lua"
TRAJECTORY_BUILDER_2D.use_imu_data = false
POSE_GRAPH.constraint_builder.global_localization_min_score = 0.8
POSE_GRAPH.constraint_builder.min_score = 0.65
return options
