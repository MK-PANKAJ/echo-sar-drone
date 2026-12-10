# FloodRegion.msg
# Sent by: ECHO-SAR Intelligence
# Consumed by: ECHO-SAR Autonomy
#
# Represents a detected flood/water region.

std_msgs/Header header

string event_id

# Approximate center of the flood region
float64 center_latitude
float64 center_longitude

# Approximate affected radius in meters
float32 radius_m

# Detection confidence [0.0, 1.0]
float32 confidence

# Water probability (average over region) [0.0, 1.0]
float32 water_probability

# Sensor sources used
string[] sensor_sources

# Whether the region has been persistent over multiple observations
bool temporally_persistent
float32 persistence_seconds
