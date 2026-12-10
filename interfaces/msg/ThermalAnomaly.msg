# ThermalAnomaly.msg
# Sent by: ECHO-SAR Intelligence
# Consumed by: ECHO-SAR Autonomy
#
# Represents a thermal anomaly from the MLX90640 sensor.
# NOTE: A thermal anomaly alone does NOT constitute a confirmed survivor.
# It should trigger additional investigation, not immediate mission commitment.

std_msgs/Header header

string event_id

# Peak temperature in the anomaly region (Celsius)
float32 peak_temperature_celsius

# Local background temperature (Celsius)
float32 background_temperature_celsius

# Temperature excess above background (Celsius)
float32 delta_temperature_celsius

# Thermal anomaly score [0.0, 1.0]
float32 anomaly_score

# Number of pixels forming the anomaly cluster
int32 cluster_size_pixels

# Spatial persistence count (how many consecutive frames detected)
int32 spatial_persistence_frames

# Temporal persistence count (how many seconds anomaly has been tracked)
float32 temporal_persistence_seconds

# Estimated geographic position (if geo-localizable)
bool geo_localizable
float64 latitude
float64 longitude
float32 altitude_m
float32 position_uncertainty_m
