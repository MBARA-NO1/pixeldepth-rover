# time_sync_resp (4.6): published by the phone on /phone/time_sync_resp for every request.
uint32 id               # copied from the request
int64 pi_t1_ns          # copied from the request
int64 phone_mono_ns     # phone SystemClock.elapsedRealtimeNanos() when the request arrived
int64 phone_unix_ms     # phone System.currentTimeMillis() at the same moment
