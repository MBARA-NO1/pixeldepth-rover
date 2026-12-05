# markers (4.4): ArUco landmarks registered in the phone's local map.
std_msgs/Header header   # frame_id: phone_map; stamp: observation time (see PhoneStamp)

PhoneStamp phone
geometry_msgs/Pose camera   # camera when the snapshot was made; z = 0, orientation = yaw only (REP-103)
Marker[] markers
