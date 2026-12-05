# pose.ground (4.2): floor estimate on the phone.
std_msgs/Header header

PhoneStamp phone
bool fit_valid
float64 camera_height_m   # NaN = null
float64 slope_deg
int64 fit_age_ms          # -1 = null
string source             # how the floor was estimated: SOURCE_RANSAC or SOURCE_MOUNT_PRIOR (spec v0.5)
                          # (passed through as sent; any other value is from a newer phone)

string SOURCE_RANSAC=RANSAC              # floor fitted (fit_valid = true)
string SOURCE_MOUNT_PRIOR=MOUNT_PRIOR    # no fit; the mount height (hello mount_height_m) is assumed
