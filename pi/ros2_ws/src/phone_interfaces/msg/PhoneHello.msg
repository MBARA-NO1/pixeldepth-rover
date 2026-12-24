# hello (4.1): published latched by the phone when it starts the link.
std_msgs/Header header   # stamp: phone wall clock (not time-synced yet)

PhoneStamp phone
string device
string app_version
float64 mount_height_m       # NaN = null
float64 map_cell_m
string aruco_dictionary
float64 aruco_side_m
float64 max_mapping_range_m
string config_json           # the same settings as JSON, plus any the phone adds later
