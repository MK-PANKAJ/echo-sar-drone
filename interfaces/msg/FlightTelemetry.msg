# FlightTelemetry.msg
# Sent by: ECHO-SAR Flight
# Consumed by: ECHO-SAR Autonomy
#
# Complete drone telemetry state from the Flight layer.
# This is the primary feedback channel from Flight to Autonomy.

std_msgs/Header header

# --- Position ---
float64 latitude
float64 longitude
float32 altitude_m            # meters above sea level
float32 altitude_relative_m   # meters above home/takeoff point

# --- Velocity (NED frame, m/s) ---
float32 velocity_north_ms
float32 velocity_east_ms
float32 velocity_down_ms

# --- Attitude (radians) ---
float32 roll_rad
float32 pitch_rad
float32 yaw_rad

# --- Battery ---
float32 battery_voltage_v
float32 battery_current_a
float32 battery_remaining_pct    # [0.0, 100.0]
float32 battery_consumed_mah

# --- GPS ---
int32 gps_satellite_count
float32 gps_hdop
float32 gps_vdop
# Values: "GOOD", "DEGRADED", "LOST", "GPS_DENIED"
string gps_status

# --- Flight State ---
# Values: "DISARMED", "ARMED", "TAKEOFF", "HOVER", "MISSION", "RTH", "LAND", "EMERGENCY"
string flight_mode
bool armed
bool failsafe_active

# --- Estimator Health ---
float32 estimator_confidence     # [0.0, 1.0]
bool estimator_healthy

# --- Sensor Health ---
bool gps_healthy
bool imu_healthy
bool rangefinder_healthy
bool optical_flow_healthy
