# Where a phone observation came from and when it was made (PHONE_PI_INTERFACE.md 3.2).
# Embedded in the messages that carry phone observations.
#
# The header.stamp of the enclosing message is the observation time on the Pi clock:
#   time_synced = true : t_mono_ns + offset_ns (section 5)
#   time_synced = false: no clock offset yet, so the phone wall clock (t_unix_ms)
# The phone applies the latest /phone/time_offset itself before publishing.

uint32 map_epoch      # local map generation; coordinates of different epochs do not match
int64 seq             # observation number; messages from one frame share it (restarts from 0 when the link starts)
int64 phone_mono_ns   # t_mono_ns: phone elapsedRealtimeNanos at the observation
int64 phone_unix_ms   # t_unix_ms: phone wall clock at the observation
bool time_synced
