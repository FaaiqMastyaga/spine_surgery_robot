# The spine_align executive's state, published at 10 Hz and on every phase change.
std_msgs/Header header
string phase               # idle, approaching, aligning, holding, retracting, stopped, error
string segment
string request_id          # the action goal's UUID (hex)
float64 position_error_mm
float64 angle_error_deg
float64 plan_moved_mm      # NaN when the DRB is not visible
int8 servo_status
string servo_status_text
string reason
