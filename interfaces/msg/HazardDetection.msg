# HazardDetection.msg
# Sent by: ECHO-SAR Intelligence
# Consumed by: ECHO-SAR Autonomy
#
# Represents a detected environmental hazard.

std_msgs/Header header

string event_id

# Hazard category
# Values: "fire", "thermal_hotspot", "flood", "obstacle", "unsafe_terrain", "comms_dead_zone"
string hazard_type

# Severity [0.0, 1.0]
float32 severity

# Combined detection confidence [0.0, 1.0]
float32 confidence

# Estimated geographic position
float64 latitude
float64 longitude
float32 altitude_m

# Position uncertainty radius (meters)
float32 position_uncertainty_m

# Sensor sources that contributed
string[] sensor_sources

# For thermal hazards: temperature in Celsius
float32 temperature_celsius

# For area hazards: approximate affected radius in meters
float32 affected_radius_m
