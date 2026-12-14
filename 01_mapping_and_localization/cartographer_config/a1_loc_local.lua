include "a1_noimu_localization.lua"
POSE_GRAPH.global_sampling_ratio = 0.001
POSE_GRAPH.constraint_builder.global_localization_min_score = 0.95
POSE_GRAPH.constraint_builder.fast_correlative_scan_matcher.linear_search_window = 0.5
POSE_GRAPH.constraint_builder.fast_correlative_scan_matcher.angular_search_window = math.rad(10.)
return options
