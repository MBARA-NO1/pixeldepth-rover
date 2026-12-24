# phone_map -> ENU for the phone's own map display (4.8), from rover_localization/localizer at 2 Hz.
# Position and heading come from GNSS; the phone places its local map with
#   east  = r cos(theta) + f sin(theta) + east_m      (r = right, f = forward in the phone's local map)
#   north = -r sin(theta) + f cos(theta) + north_m
# Use it only when valid, less than 3 s old and map_epoch equals the phone's current epoch.
std_msgs/Header header      # frame_id: enu

uint32 map_epoch
bool valid                  # false: no usable transform yet; the numbers below are NaN
bool heading_from_gnss      # true: theta from the RTK track; false: provisional, from a compass
float64 theta_deg           # true heading of the phone_map forward axis, clockwise
float64 theta_sigma_deg
float64 east_m              # ENU position of the phone_map origin
float64 north_m
float64 position_sigma_m
float64 gnss_age_s
string rtk                  # "none" / "single" / "float" / "fixed"
string heading_source       # sources behind theta, e.g. "trajectory" or "phone_compass"
float64 datum_lat_deg       # ENU origin; a change means older ENU positions do not match
float64 datum_lon_deg
float64 camera_lat_deg
float64 camera_lon_deg
