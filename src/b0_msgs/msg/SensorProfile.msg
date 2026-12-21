# Immutable sensor capability/mount description.
# Optional numeric fields use 0.0 / empty string when not applicable.
string sensor_id
string sensor_type
string topic
string frame_id
string source_frame_id
uint32 beams
uint32 bins
float32 rate_hz
float32 horizontal_fov_rad
float32 vertical_fov_rad
float32 range_min_m
float32 range_max_m
float32[3] mount_xyz_m
float32[3] mount_rpy_rad
float32 hardware_vertical_fov_rad
float32 hardware_rate_hz
