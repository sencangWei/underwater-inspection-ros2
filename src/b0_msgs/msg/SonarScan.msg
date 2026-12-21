# Canonical sonar scan in the vehicle body FRD frame.
# ranges_m is NaN for beams with no valid return.
std_msgs/Header header
b0_msgs/SensorProfile profile
float32[] ranges_m
float32[] azimuth_rad
float32[] elevation_rad
float32[] intensities
