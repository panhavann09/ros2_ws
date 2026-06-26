# 7-DOF RobStride Arm — ROS 2 + MATLAB Simulink Control Guide

---

## Prerequisites

| Item | Requirement |
|---|---|
| ROS 2 | Humble |
| MATLAB | R2022b or newer |
| MATLAB Toolboxes | ROS Toolbox, Simulink |
| Hardware | 7 RobStride motors on `can0` @ 1 Mbps |

Motor layout (base → wrist):

| Joint | Model | Max Torque | Max Velocity |
|---|---|---|---|
| J1, J2 | RS04 | 120 Nm | 15 rad/s |
| J3, J4 | RS06 | 60 Nm | 20 rad/s |
| J5 | RS02 | 17 Nm | 44 rad/s |
| J6 | RS00 | 17 Nm | 50 rad/s |
| J7 | RS05 | 17 Nm | 33 rad/s |

---

## Part 1 — ROS 2 Setup

### 1.1 Build the workspace (one-time)

```bash
cd /home/panha/ros2_ws
source /opt/ros/humble/setup.bash
colcon build --packages-select arm_msgs arm_control
```

### 1.2 Check CAN hardware

```bash
ip link show can0
```

You should see `state UP`. If not, bring it up manually:

```bash
sudo ip link set can0 type can bitrate 1000000
sudo ip link set can0 up
```

> The launch file runs this automatically on startup, but it is good to confirm the hardware is connected first.

### 1.3 Launch the arm

```bash
source /opt/ros/humble/setup.bash
source /home/panha/ros2_ws/install/setup.bash
ros2 launch arm_control arm_simulink.launch.py
```

Expected terminal output:

```
[simulink_bridge] joint1 (id=1) enabled
[simulink_bridge] joint2 (id=2) enabled
[simulink_bridge] joint3 (id=3) enabled
[simulink_bridge] joint4 (id=4) enabled
[simulink_bridge] joint5 (id=5) enabled
[simulink_bridge] joint6 (id=6) enabled
[simulink_bridge] joint7 (id=7) enabled
[simulink_bridge] Homing: moving all joints to home position...
[simulink_bridge] Homing: max joint error = 12.4 deg
[simulink_bridge] Homing: max joint error =  3.1 deg
[simulink_bridge] Homing: max joint error =  0.8 deg
[simulink_bridge] Homing complete — all joints within 2.9 deg.
[simulink_bridge] Ready to accept Simulink commands.
[joint_state_feedback] JointStateFeedbackNode ready | CAN=can0 (passive)
```

> **Wait for "Ready to accept Simulink commands" before touching Simulink.**

Two nodes are started by the launch file:

| Node | Role |
|---|---|
| `simulink_bridge` | Enables motors, runs homing, receives Simulink commands |
| `joint_state_feedback` | Passive CAN listener, publishes joint state feedback |

### 1.4 Verify topics (second terminal)

```bash
source /opt/ros/humble/setup.bash
source /home/panha/ros2_ws/install/setup.bash
ros2 topic list | grep simulink
```

Expected:

```
/simulink/arm_status
/simulink/joint_angles
/simulink/joint_command
/simulink/joint_feedback
/simulink/joint_states
```

### 1.5 Confirm arm is READY

```bash
ros2 topic echo /simulink/arm_status --once
```

```yaml
state: 2          # 0=STARTING  1=HOMING  2=READY  3=FAULT
homing_done: true
simulink_active: false
joint_fault: [false, false, false, false, false, false, false]
max_temperature: 0.0
```

`state: 2` means the arm is **READY**. Proceed to MATLAB.

---

## Part 2 — MATLAB Simulink Setup

### 2.1 Check required toolboxes

In the MATLAB Command Window:

```matlab
ver('ros')
```

You need **ROS Toolbox** and **Simulink** installed. If missing, install via the Add-On Explorer.

### 2.2 Generate custom messages (one-time only)

Run in the MATLAB Command Window:

```matlab
ros2genmsg('/home/panha/ros2_ws/src/arm_msgs')
```

MATLAB will print:

```
Generating message files for package arm_msgs...
  arm_msgs/ArmStatus
  arm_msgs/JointAngles
  arm_msgs/JointCommand
  arm_msgs/JointFeedback
Done.
```

> **Restart MATLAB after this step.** Custom message types do not appear in Simulink blocks until MATLAB is restarted.

### 2.3 Set ROS 2 Domain ID

Run this every time MATLAB starts (or add it to your `startup.m`):

```matlab
setenv('ROS_DOMAIN_ID', '0')
```

This must match `ROS_DOMAIN_ID=0` on the Linux machine.

---

## Part 3 — Building the Simulink Model

Open a new Simulink model and add the blocks below.

### 3.1 Send joint position commands (simple — no custom messages)

This is the easiest approach. Uses a standard `std_msgs/Float64MultiArray` — no custom message generation needed.

```
[Constant]       [Blank Message]         [Bus Assignment]    [Publish]
 Value:      →    Type:              →    Field: Data     →   Topic:
 [0;0;0;         std_msgs/                                   /simulink/joint_angles
  0;0;0;0]       Float64MultiArray                           Type:
 (7×1, double)                                               std_msgs/Float64MultiArray
```

**Block settings:**

| Block | Parameter | Value |
|---|---|---|
| Constant | Value | `[0; 0; 0; 0; 0; 0; 0]` |
| Constant | Output data type | `double` |
| Blank Message | Message type | `std_msgs/Float64MultiArray` |
| Bus Assignment | Fields to assign | `Data` |
| Publish | Topic | `/simulink/joint_angles` |
| Publish | Message type | `std_msgs/Float64MultiArray` |

> All 7 values are joint positions in **radians**.

---

### 3.2 Send full MIT commands (custom message)

Use this when you need to control velocity feedforward, torque feedforward, or per-joint gains from Simulink.

```
[Constant ×5]    [Blank Message]         [Bus Assignment]    [Publish]
 position    →    Type:              →    Fields:         →   Topic:
 velocity         arm_msgs/               position            /simulink/joint_command
 kp               JointCommand            velocity            Type:
 kd                                       kp                  arm_msgs/JointCommand
 torque                                   kd
                                          torque
```

**Block settings:**

| Block | Parameter | Value |
|---|---|---|
| Blank Message | Message type | `arm_msgs/JointCommand` |
| Bus Assignment | Fields to assign | `position`, `velocity`, `kp`, `kd`, `torque` |
| Publish | Topic | `/simulink/joint_command` |
| Publish | Message type | `arm_msgs/JointCommand` |

> For pure position control: connect `[0;0;0;0;0;0;0]` to `velocity`, `torque`.  
> Connect `[0;0;0;0;0;0;0]` to `kp` and `kd` to use the YAML defaults.

---

### 3.3 Receive joint feedback

```
[Subscribe]          [Bus Selector]          [Scope / To Workspace]
 Topic:          →    Fields:            →
 /simulink/           position (7×1 rad)
 joint_feedback        velocity (7×1 rad/s)
 Type:                effort   (7×1 Nm)
 arm_msgs/            temperature (7×1 °C)
 JointFeedback
```

**Block settings:**

| Block | Parameter | Value |
|---|---|---|
| Subscribe | Topic | `/simulink/joint_feedback` |
| Subscribe | Message type | `arm_msgs/JointFeedback` |
| Bus Selector | Output signals | `position`, `velocity`, `effort`, `temperature` |

---

### 3.4 Read arm status

Use this to gate your command blocks — only send commands when the arm is READY.

```
[Subscribe]          [Bus Selector]          [Switch / Enable]
 Topic:          →    Fields:            →
 /simulink/           homing_done (bool)
 arm_status           simulink_active (bool)
 Type:                state (uint8)
 arm_msgs/
 ArmStatus
```

**Block settings:**

| Block | Parameter | Value |
|---|---|---|
| Subscribe | Topic | `/simulink/arm_status` |
| Subscribe | Message type | `arm_msgs/ArmStatus` |
| Bus Selector | Output signals | `homing_done`, `state`, `simulink_active` |

**State values:**

| `state` value | Meaning |
|---|---|
| `0` | STARTING |
| `1` | HOMING |
| `2` | READY — safe to send commands |
| `3` | FAULT |

Connect `homing_done` to an **Enable** port on the subsystem that publishes joint commands so that commands are only sent after homing is complete.

---

### 3.5 Simulation settings

Go to **Simulation → Model Settings → Solver**:

| Setting | Value |
|---|---|
| Type | Fixed-step |
| Solver | `ode1` (Euler) or `discrete` |
| Fixed-step size | `0.02` (= 50 Hz, matches feedback node) |
| Stop time | `inf` |

---

## Part 4 — Running and Stopping

### 4.1 Start sequence

1. Confirm terminal shows **"Ready to accept Simulink commands"**
2. In MATLAB, run `setenv('ROS_DOMAIN_ID', '0')` if not in `startup.m`
3. Press **Run ▶** in Simulink
4. The arm will begin tracking the commanded joint angles

### 4.2 Stop sequence (important — follow this order)

1. Press **Stop ■** in Simulink first — this stops sending commands
2. The ROS 2 watchdog detects no commands after 0.5 s and holds the last position
3. Press **Ctrl+C** in the launch terminal — the bridge returns all joints to 0 rad and disables motor torque

> **Never kill the terminal first.** Always stop Simulink before stopping ROS 2.

---

## Part 5 — Quick Reference

### Topics

| Direction | Topic | Message type | Purpose |
|---|---|---|---|
| MATLAB → arm | `/simulink/joint_angles` | `std_msgs/Float64MultiArray` | Simple position command (7 rad values) |
| MATLAB → arm | `/simulink/joint_command` | `arm_msgs/JointCommand` | Full MIT: pos + vel + kp + kd + torque |
| arm → MATLAB | `/simulink/joint_feedback` | `arm_msgs/JointFeedback` | Position, velocity, effort, temperature |
| arm → MATLAB | `/simulink/joint_states` | `sensor_msgs/JointState` | Standard feedback (no custom msg needed) |
| arm → MATLAB | `/simulink/arm_status` | `arm_msgs/ArmStatus` | Homing state, watchdog, fault flags |

### Custom message fields

**`arm_msgs/JointCommand`** (MATLAB → arm):

| Field | Type | Unit | Notes |
|---|---|---|---|
| `position` | `float64[7]` | rad | Target joint angles |
| `velocity` | `float64[7]` | rad/s | Feedforward velocity, 0 for position control |
| `torque` | `float64[7]` | Nm | Feedforward torque, 0 for position control |
| `kp` | `float64[7]` | Nm/rad | 0 = use YAML default |
| `kd` | `float64[7]` | Nm·s/rad | 0 = use YAML default |

**`arm_msgs/JointFeedback`** (arm → MATLAB):

| Field | Type | Unit | Notes |
|---|---|---|---|
| `position` | `float64[7]` | rad | Measured joint positions |
| `velocity` | `float64[7]` | rad/s | Measured joint velocities |
| `effort` | `float64[7]` | Nm | Measured joint torques |
| `temperature` | `float32[7]` | °C | Motor temperatures |

**`arm_msgs/ArmStatus`** (arm → MATLAB):

| Field | Type | Notes |
|---|---|---|
| `state` | `uint8` | 0=STARTING 1=HOMING 2=READY 3=FAULT |
| `homing_done` | `bool` | True once arm reached home position |
| `simulink_active` | `bool` | True if commands received within 0.5 s |
| `joint_fault` | `bool[7]` | Per-joint fault flags |
| `max_temperature` | `float32` | Hottest motor temperature (°C) |

### YAML tunable parameters (`config/robstride_motors.yaml`)

| Parameter | Default | Description |
|---|---|---|
| `kp` | `[100,100,100,100,30,30,30]` | MIT position gain per joint |
| `kd` | `[5,5,5,5,1,1,1]` | MIT damping gain per joint |
| `home_position_rad` | `[0,0,0,0,0,0,0]` | Startup home position |
| `home_timeout_sec` | `10.0` | Max time to wait for homing |
| `home_tolerance_rad` | `0.05` | ~2.9 deg, homing settle threshold |
| `watchdog_timeout` | `0.5` | Seconds before watchdog warns |
| `feedback_rate_hz` | `50.0` | Feedback publish rate |
| `joint_min_rad` | `[-π … ]` | Per-joint lower limit |
| `joint_max_rad` | `[+π … ]` | Per-joint upper limit |

### Troubleshooting

| Symptom | Cause | Fix |
|---|---|---|
| `ros2 topic list` shows nothing | ROS 2 not sourced | Run `source /opt/ros/humble/setup.bash && source install/setup.bash` |
| Simulink blocks show no topics | Domain ID mismatch | Run `setenv('ROS_DOMAIN_ID','0')` in MATLAB |
| Custom message types missing | `ros2genmsg` not run or MATLAB not restarted | Run `ros2genmsg(...)` then restart MATLAB |
| Motors do not move | Homing not finished | Wait for "Ready" log message before running Simulink |
| `state: 3` (FAULT) in arm_status | Motor fault on CAN bus | Check CAN wiring and motor power supply |
| Arm does not stop smoothly | Simulink stopped after ROS 2 | Always stop Simulink **before** Ctrl+C on the terminal |
