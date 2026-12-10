# time_sync_req (4.6): published by phone_bridge on /phone/time_sync_req at 1 Hz.
# The phone answers at once on /phone/time_sync_resp with the same id and pi_t1_ns.
uint32 id
int64 pi_t1_ns   # Pi clock (time.time_ns()) just before publishing
