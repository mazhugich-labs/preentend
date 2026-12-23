# Mesh-section samples and corresponding tool poses. No timing or joint motion.
# points remain on the surface; tool_poses include the configured outward standoff.
uint8 robot_id
string name
geometry_msgs/Point[] points
float64 length
# Ordered bottom to top: lower XY boundary (0) to longitudinal XZ boundary (N).
uint32 index
# Distance along the reference surface curve from the lower boundary.
float64 reference_distance
# Cutting plane in the response frame: plane_normal.dot(point) + plane_offset = 0.
geometry_msgs/Vector3 plane_normal
float64 plane_offset
# Constrained smoothed outward unit directions, one per surface point/tool pose.
# Lower boundary: bbox XY; upper boundary: bbox XZ; all endpoints: bbox X (parallel to XY and mid-plane XZ).
geometry_msgs/Vector3[] normals
# TCP poses, with position = points[i] + tool_offset * normals[i].
# Tool X follows the smoothed section tangent with robot-specific longitudinal sign.
geometry_msgs/Pose[] tool_poses
# Length of the sampled TCP-position polyline, in meters.
float64 tool_length
