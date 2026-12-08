# JAKA controller status (status stream, port 10000), published by jaka_node at its poll rate
std_msgs/Header header
bool connected                 # false -> every other field is invalid
bool powered_on
bool enabled
bool in_position               # not moving
bool emergency_stop            # e-stop button pressed
bool protective_stop
bool collision_stop
string error_msg
float64[] joint_positions      # rad, 6 values (same as /joint_states)
