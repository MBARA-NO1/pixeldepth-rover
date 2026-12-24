# State of the GNSS + compass localization (rover_localization/gnss_compass_localizer), no phone.
# Angles in degrees, clockwise from true north. NaN = not available.
std_msgs/Header header

string state                 # "waiting_gnss" / "waiting_heading" / "ok" / "gnss_stale"
string rtk                   # of the last GNSS sample: none / single / float / fixed
float64 h_acc_m
float64 gnss_age_s
float64 heading_deg          # rover forward, used for the pose
float64 heading_sigma_deg
string heading_source        # "compass", "compass-bias" (bias learned from the track), "track", "hold"
float64 compass_heading_deg  # compass/reading true_heading_deg as received
bool compass_disturbed
float64 compass_bias_deg     # compass - RTK track heading, learned while driving straight
int32 bias_samples
float64 track_heading_deg    # heading of the last straight RTK segment
float64 track_age_s
