# One confirmed hazard (SyRS "Custom messages").
# The position frame is given by the header of the HazardArray that carries it.

uint32 id                            # stable ID, unique within a run
string class_name                    # detector class, e.g. "at_mine"
geometry_msgs/Point position         # estimated position in the map frame, metres
float32 confidence                   # detector confidence, 0.0 to 1.0
uint32 observations                  # number of detections merged into this hazard
builtin_interfaces/Time first_seen
builtin_interfaces/Time last_seen
