# Join to ModuleMap by mission_id and module_map_revision before reading individual measurements.
std_msgs/Header header
unique_identifier_msgs/UUID mission_id
uint32 module_map_revision
ModuleMeasurement[] measurements
