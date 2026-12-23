uint8 robot_id
# Length of the surface reference connecting the two boundary paths.
float64 reference_length
# N equal gaps imply N-1 intermediate paths and N+1 paths including both boundaries.
uint32 interval_count
float64 spacing
# N+1 surface anchors, bottom to top: lower boundary to longitudinal boundary.
geometry_msgs/Point[] sample_points
