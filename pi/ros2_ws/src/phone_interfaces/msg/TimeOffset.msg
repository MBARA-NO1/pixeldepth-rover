# Phone clock -> Pi clock (section 5): t_pi_ns = phone_mono_ns + offset_ns
std_msgs/Header header

bool valid            # false until enough time_sync_resp samples arrived on this connection
int64 offset_ns
int64 rtt_ns          # smallest round trip among the samples used
int64 spread_ns       # max - min offset of the samples used (target: within +-10 ms)
uint32 samples_used
uint32 samples_total  # samples in the window
