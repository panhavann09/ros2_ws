std_msgs/Header header

# Measured joint positions (rad)
float64[7] position

# Measured joint velocities (rad/s)
float64[7] velocity

# Measured joint torques (Nm)
float64[7] effort

# Motor temperatures (degC) — monitor to avoid overheating
float32[7] temperature
