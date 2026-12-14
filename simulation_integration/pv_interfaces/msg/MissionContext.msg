# A mission UUID spans all phases. Only the active survey opens mapping at the first track.
uint8 SURVEY=0
uint8 PLANNING=1
uint8 INSPECTION=2
uint8 RETURNING=3
uint8 FINISHED=4
uint8 FAILED=5
std_msgs/Header header
unique_identifier_msgs/UUID mission_id
string house_id
builtin_interfaces/Time started_at
sensor_msgs/NavSatFix map_origin
bool active
uint8 phase
