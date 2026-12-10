# SurvivorDetection.msg
# Sent by: ECHO-SAR Intelligence
# Consumed by: ECHO-SAR Autonomy
#
# Represents a potential survivor detection event from the perception system.
# Confidence and uncertainty must always accompany geo-tagged coordinates.

std_msgs/Header header

# Unique event identifier
string event_id

# Detection confidence (fused from all available sensor sources) [0.0, 1.0]
float32 confidence

# RGB-only contribution to confidence [0.0, 1.0]
float32 rgb_confidence

# Thermal-only contribution to confidence [0.0, 1.0]
float32 thermal_confidence

# Estimated geographic position
float64 latitude
float64 longitude
float32 altitude_m

# Position uncertainty radius (meters, 1-sigma)
float32 position_uncertainty_m

# Sensor sources that contributed to this detection
string[] sensor_sources

# Detection class label (e.g. "person", "survivor_candidate")
string detection_class

# Bounding box in image frame (if available)
float32 bbox_x
float32 bbox_y
float32 bbox_width
float32 bbox_height
