# Health of the BLE + IMU + wheel filter, published with each estimate.
std_msgs/Header header
uint32 ble_updates_accepted
uint32 ble_updates_rejected
uint32 late_rejected       # older than max_delay_s; dropped
uint32 rollbacks           # late observations merged by re-running buffered events
uint32 unknown_beacons
bool slip_detected
bool pose_search_active
uint32 pose_searches
uint32 handovers
string[] beacon_ids
float64[] beacon_offsets_db
