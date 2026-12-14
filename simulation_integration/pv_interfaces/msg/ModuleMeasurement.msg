# Only VALID_NORMAL and VALID_HOTSPOT are usable observations. image_stamp is sensor time.
uint8 UNOBSERVED=0
uint8 REJECTED=1
uint8 VALID_NORMAL=2
uint8 VALID_HOTSPOT=3
uint32 module_id
uint8 state
builtin_interfaces/Time image_stamp
float32 mean_temperature_c
float32 max_temperature_c
uint32 valid_pixel_count
string reason
