# The camera lock consistency check (spine_camera_lock, pivot mode), on /camera_lock/status.
std_msgs/Header header        # stamp: publish time, frame_id: elfin_base_link
string state                  # locking, ok, unverified, stale
float64 position_error_mm     # latest sample since the lock; NaN when none
float64 angle_error_deg
