# obstacles (4.3): one obstacle-map snapshot of the phone. An empty list is meaningful:
# no obstacle within the mapped range. Obstacles have no ID (the phone renumbers them every
# snapshot); matching them over time is up to the Pi.
std_msgs/Header header   # frame_id: phone_map; stamp: observation time (see PhoneStamp)

PhoneStamp phone
geometry_msgs/Pose camera   # camera when the snapshot was made; z = 0, orientation = yaw only (REP-103)
Obstacle[] obstacles
