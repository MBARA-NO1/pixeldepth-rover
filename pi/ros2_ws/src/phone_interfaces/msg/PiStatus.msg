# Input to phone_bridge: what to show on the phone as pi_status (4.7).
# Publish it on /pi/status (for example from geo_mapper); phone_bridge forwards the latest one at 1 Hz.
string rtk                 # "none" / "single" / "float" / "fixed"
float64 h_acc_m            # NaN = null
int32 sats                 # -1 = null
string heading_source      # e.g. "phone_compass"
int32 mapped_obstacles     # -1 = null
int32 mapped_markers       # -1 = null
