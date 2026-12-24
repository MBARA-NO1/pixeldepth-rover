# One navigation solution of the ZED-F9P (UBX NAV-PVT), published by rover_localization/f9p_gnss.
# The same position is also published as sensor_msgs/NavSatFix on /fix.
std_msgs/Header header   # stamp: Pi time of reception minus latency_s; frame_id: gnss_antenna

string rtk               # "none" / "single" / "float" / "fixed" (same values as pi_status 4.7)
uint8 fix_type           # NAV-PVT fixType: 0 none, 2 2D, 3 3D, ...
uint8 num_sv             # satellites used
float64 lat_deg
float64 lon_deg
float64 height_m         # above the WGS84 ellipsoid
float64 h_msl_m          # above mean sea level
float64 h_acc_m
float64 v_acc_m
float64 ground_speed_mps
float64 heading_motion_deg   # course over ground, clockwise from true north
float64 rtcm_age_s       # time since the last correction data was sent to the receiver; NaN = none yet
uint64 rtcm_bytes        # correction bytes sent since start
uint32 itow_ms           # GPS time of week of the solution
