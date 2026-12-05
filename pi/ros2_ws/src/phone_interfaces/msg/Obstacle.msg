# One floor obstacle (obstacles.items, 4.3) in the phone_map frame of the enclosing message.
# phone_map follows REP-103: x = phone forward, y = left (= -phone x), z = up.
geometry_msgs/Point position   # x = forward_m, y = -x_m, z = 0 (on the floor)
float64 length_m   # extent along phone_map x (phone forward)
float64 width_m    # extent along phone_map y (phone x)
float64 height_m
int32 cells
float64 distance_m    # from the camera, as sent by the phone
float64 bearing_deg   # from the camera view direction, as sent: clockwise positive
