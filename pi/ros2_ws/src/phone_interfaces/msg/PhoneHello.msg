# hello (4.1): sent once by the phone right after it connects. Published latched.
std_msgs/Header header   # stamp: Pi receive time

PhoneStamp phone
string device
string app_version
float64 mount_height_m       # NaN = null
float64 map_cell_m
string aruco_dictionary
float64 aruco_side_m
float64 max_mapping_range_m
string config_json           # the whole "config" object, for fields this message does not know yet
