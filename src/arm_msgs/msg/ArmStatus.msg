std_msgs/Header header

# Overall arm state
# 0 = STARTING   (node initialising, motors not yet enabled)
# 1 = HOMING     (moving to home position)
# 2 = READY      (homing done, accepting Simulink commands)
# 3 = FAULT      (one or more motors reported a fault)
uint8 state

uint8 STARTING = 0
uint8 HOMING   = 1
uint8 READY    = 2
uint8 FAULT    = 3

# True once the arm has reached home position
bool homing_done

# True if a Simulink command arrived within the watchdog timeout
bool simulink_active

# Per-joint fault flags (true = fault on that joint)
bool[7] joint_fault

# Highest motor temperature across all joints (degC)
float32 max_temperature
