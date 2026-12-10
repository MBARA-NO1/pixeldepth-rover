# State of the phone_map -> ENU estimate (PHONE_PI_INTERFACE.md 6.3), from rover_localization/localizer.
# theta = true heading (deg, clockwise from north) of the phone_map forward axis.
# NaN = not available.
std_msgs/Header header

uint32 map_epoch
string state               # "waiting_phone" / "waiting_gnss" / "waiting_heading" / "ok" / "vio_only"
string heading_source      # sources used for theta, e.g. "trajectory+witmotion"
float64 theta_deg
float64 theta_sigma_deg
float64 theta_trajectory_deg       # RTK track vs VIO track alignment
float64 theta_trajectory_sigma_deg
float64 theta_witmotion_deg
float64 theta_phone_compass_deg
float64 trajectory_span_m          # largest distance between the VIO points used for the alignment
float64 position_sigma_m
float64 gnss_age_s                 # since the last GNSS sample used for the position
string rtk                         # of the last GNSS sample
