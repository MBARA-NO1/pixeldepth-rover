# pose.ground (4.2): floor estimate on the phone.
std_msgs/Header header

PhoneStamp phone
bool fit_valid
float64 camera_height_m   # NaN = null
float64 slope_deg
int64 fit_age_ms          # -1 = null
string source             # how the floor was estimated (display string, e.g. "RANSAC")
