# The phone's current local map generation (hello, map_reset 4.5). Published latched, on change.
# When it changes, phone_map coordinates restart from a new origin and the phone_map -> ENU
# transform must be estimated again. Maps already converted to lat/lon stay valid.
std_msgs/Header header   # stamp: when the phone published it (Pi clock if time-synced, else phone wall clock)

uint32 map_epoch
string reason   # map_reset reason ("map_reset_by_user", "arcore_session_resumed"), or "hello" when the phone starts the link
