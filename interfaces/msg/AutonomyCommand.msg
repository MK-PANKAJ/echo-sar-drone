# AutonomyCommand.msg
# Sent by: ECHO-SAR Autonomy
# Consumed by: ECHO-SAR Flight
#
# A validated high-level navigation command from Autonomy.
# The Flight layer MUST validate this command against safety constraints
# before forwarding it to Pixhawk/MAVLink.
#
# IMPORTANT: This message must never bypass the Flight safety layer.

std_msgs/Header header

# Unique command identifier (for tracking/logging)
string command_id

# Mission context
string mission_id

# Command type
# Values: "TAKEOFF", "LAND", "WAYPOINT", "POSITION", "VELOCITY",
#         "RETURN_TO_HOME", "EMERGENCY_LAND", "HOVER", "ARM", "DISARM"
string command_type

# Human-readable reason for this command (for logging and explainability)
string reason

# --- Target Position (for WAYPOINT / POSITION commands) ---
float64 target_latitude
float64 target_longitude
float32 target_altitude_m

# --- Target Velocity (for VELOCITY commands, NED frame, m/s) ---
float32 target_velocity_north_ms
float32 target_velocity_east_ms
float32 target_velocity_down_ms

# --- Constraints ---
float32 max_speed_ms        # Maximum allowed speed for this command
float32 acceptance_radius_m # Waypoint acceptance radius

# --- Priority ---
# Values: "NORMAL", "HIGH", "EMERGENCY"
string priority
