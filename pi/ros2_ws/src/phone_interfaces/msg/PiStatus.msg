# What to show on the phone (pi_status, 4.7). Publish it on /pi/status at about 1 Hz (for example
# from geo_mapper); the phone subscribes to it directly and treats it as stale after 3 s.
string rtk                 # "none" / "single" / "float" / "fixed"
float64 h_acc_m            # NaN = null
int32 sats                 # -1 = null
string heading_source      # e.g. "phone_compass"
int32 mapped_obstacles     # -1 = null
int32 mapped_markers       # -1 = null
