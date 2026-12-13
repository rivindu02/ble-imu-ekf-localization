# One BLE advertisement received from a surveyed beacon.
# header.stamp is the acquisition time; header.frame_id is the receiver frame.
std_msgs/Header header
string beacon_id
float64 rssi_dbm
