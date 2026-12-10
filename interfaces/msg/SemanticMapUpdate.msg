# SemanticMapUpdate.msg
# Sent by: ECHO-SAR Intelligence
# Consumed by: ECHO-SAR Autonomy
#
# Incremental update to the semantic map layer.

std_msgs/Header header

# Which layer is being updated
# Values: "occupancy", "flood", "hazard", "survivor", "thermal", "terrain", "uncertainty", "communication"
string layer

# Update type: "add", "update", "remove"
string update_type

# Geographic bounds of the update
float64 min_latitude
float64 max_latitude
float64 min_longitude
float64 max_longitude

# Confidence of this map update [0.0, 1.0]
float32 confidence

# Optional: serialized layer data (implementation-specific)
uint8[] data
string data_encoding   # e.g. "raw_float32_grid", "rle_compressed"
