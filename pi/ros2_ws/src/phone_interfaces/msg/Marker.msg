# One ArUco landmark (markers.items, 4.4) in the phone_map frame (REP-103).
int32 id                       # ArUco id: physically fixed, unique
geometry_msgs/Point position   # x = forward_m, y = -x_m, z = height_m
int32 observations
float64 spread_m               # quality: spread of the observations
int64 last_seen_ago_ms
