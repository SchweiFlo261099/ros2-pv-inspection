# Revision and mission_id identify the snapshot. A frozen map is immutable during inspection.
std_msgs/Header header
unique_identifier_msgs/UUID mission_id
uint32 revision
bool frozen
Module[] modules
