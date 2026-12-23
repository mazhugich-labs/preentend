# idle, running, pausing, paused, resetting, completed, failed
string state
string message
string job_id
string scan_id
# Ownership token for /plane_slice_plan_wash/read; empty before Start or after cleanup.
string wash_plan_id
string[] active_nodes
bool can_start
bool can_resume
bool can_reset
