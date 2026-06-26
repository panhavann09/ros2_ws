std_msgs/Header header

# Target joint positions (rad) — clamped to joint_min/max_rad
float64[7] position

# Feedforward velocity (rad/s) — set all zeros for pure position control
float64[7] velocity

# Feedforward torque (Nm) — set all zeros for pure position control
float64[7] torque

# Per-joint MIT gains — if zero the YAML defaults are used
float64[7] kp
float64[7] kd
