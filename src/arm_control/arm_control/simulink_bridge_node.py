#!/usr/bin/env python3
"""
simulink_bridge_node.py
MATLAB Simulink <-> ROS 2 bridge for 7-DOF RobStride arm.

Startup sequence:
  1. Enable all motors
  2. Move every joint to home position (default: all zeros)
  3. Wait until all joints settle within home_tolerance_rad or home_timeout_sec elapses
  4. Only then start accepting commands

Simulink -> ROS 2:
  /simulink/joint_angles   std_msgs/Float64MultiArray   7 positions (rad) — simple
  /simulink/joint_command  arm_msgs/JointCommand        full MIT: pos+vel+kp+kd+torque

ROS 2 -> Simulink:
  /simulink/arm_status     arm_msgs/ArmStatus           homing state, watchdog, faults

Safety: if no command arrives within `watchdog_timeout` seconds the node stops
sending new setpoints (motors hold their last commanded position).
"""

import math
import time

import rclpy
from rclpy.node import Node
from std_msgs.msg import Float64MultiArray
from arm_msgs.msg import JointCommand, ArmStatus

from .can_setup import setup_can_interface
from .robstride_dynamics import RobstrideBus, Motor

NUM_JOINTS = 7
JOINT_NAMES = [f'joint{i + 1}' for i in range(NUM_JOINTS)]


class SimulinkBridgeNode(Node):

    def __init__(self):
        super().__init__('simulink_bridge')

        # ------------------------------------------------------------------ #
        # Parameters
        # ------------------------------------------------------------------ #
        self.declare_parameter('can_channel', 'can0')
        self.declare_parameter('can_bitrate', 1_000_000)
        self.declare_parameter('host_can_id', 0xFF)
        self.declare_parameter('motor_ids', [1, 2, 3, 4, 5, 6, 7])
        self.declare_parameter('motor_models', ['rs-00'] * NUM_JOINTS)
        self.declare_parameter('joint_directions', [1] * NUM_JOINTS)
        self.declare_parameter('joint_homing_offsets', [0.0] * NUM_JOINTS)
        self.declare_parameter('kp', [30.0] * NUM_JOINTS)
        self.declare_parameter('kd', [5.0] * NUM_JOINTS)
        self.declare_parameter('joint_min_rad', [-3.14159] * NUM_JOINTS)
        self.declare_parameter('joint_max_rad', [3.14159] * NUM_JOINTS)
        self.declare_parameter('watchdog_timeout', 0.5)
        self.declare_parameter('home_position_rad', [0.0] * NUM_JOINTS)
        self.declare_parameter('home_timeout_sec', 10.0)
        self.declare_parameter('home_tolerance_rad', 0.05)

        motor_ids      = list(self.get_parameter('motor_ids').value)
        motor_models   = list(self.get_parameter('motor_models').value)
        directions     = list(self.get_parameter('joint_directions').value)
        offsets        = list(self.get_parameter('joint_homing_offsets').value)
        self.kp        = list(self.get_parameter('kp').value)
        self.kd        = list(self.get_parameter('kd').value)
        self.jmin      = list(self.get_parameter('joint_min_rad').value)
        self.jmax      = list(self.get_parameter('joint_max_rad').value)
        watchdog_sec   = float(self.get_parameter('watchdog_timeout').value)
        self._home_pos = list(self.get_parameter('home_position_rad').value)
        self._home_tmo = float(self.get_parameter('home_timeout_sec').value)
        self._home_tol = float(self.get_parameter('home_tolerance_rad').value)

        for param_name, lst in (
            ('motor_ids', motor_ids), ('motor_models', motor_models),
            ('joint_directions', directions), ('joint_homing_offsets', offsets),
            ('kp', self.kp), ('kd', self.kd),
            ('joint_min_rad', self.jmin), ('joint_max_rad', self.jmax),
            ('home_position_rad', self._home_pos),
        ):
            if len(lst) != NUM_JOINTS:
                raise ValueError(f"Parameter '{param_name}' must have exactly {NUM_JOINTS} entries")

        # ------------------------------------------------------------------ #
        # CAN + motor bus
        # ------------------------------------------------------------------ #
        can_channel = self.get_parameter('can_channel').value
        can_bitrate = int(self.get_parameter('can_bitrate').value)

        if not setup_can_interface(can_channel, can_bitrate):
            raise RuntimeError(f"Could not bring up CAN interface '{can_channel}'")

        motors = {
            name: Motor(id=mid, model=model)
            for name, mid, model in zip(JOINT_NAMES, motor_ids, motor_models)
        }
        calibration = {
            name: {'direction': d, 'homing_offset': o}
            for name, d, o in zip(JOINT_NAMES, directions, offsets)
        }

        self.bus = RobstrideBus(can_channel, motors, calibration, bitrate=can_bitrate)
        self.bus.host_id = int(self.get_parameter('host_can_id').value)
        self.bus.connect(handshake=True)

        for name in JOINT_NAMES:
            try:
                self.bus.enable(name)
                time.sleep(0.05)
                self.get_logger().info(f'{name} (id={motors[name].id}) enabled')
            except Exception as exc:
                self.get_logger().error(f'Failed to enable {name}: {exc}')

        # ------------------------------------------------------------------ #
        # State
        # ------------------------------------------------------------------ #
        self._last_cmd_time: float = 0.0
        self._watchdog_sec = watchdog_sec
        self._ready = False
        self._arm_state = ArmStatus.STARTING
        self._joint_fault = [False] * NUM_JOINTS

        # ------------------------------------------------------------------ #
        # Subscribers
        # ------------------------------------------------------------------ #
        # Option A: simple Float64MultiArray (no custom message needed in Simulink)
        self.create_subscription(
            Float64MultiArray,
            '/simulink/joint_angles',
            self._joint_angles_cb,
            10,
        )

        # Option B: full MIT control via custom JointCommand message
        self.create_subscription(
            JointCommand,
            '/simulink/joint_command',
            self._joint_command_cb,
            10,
        )

        # ------------------------------------------------------------------ #
        # Publishers
        # ------------------------------------------------------------------ #
        self._status_pub = self.create_publisher(ArmStatus, '/simulink/arm_status', 10)

        # Watchdog + status at 2 Hz
        self.create_timer(0.5, self._watchdog_and_status)

        self.get_logger().info(
            f'SimulinkBridgeNode starting | CAN={can_channel} @ {can_bitrate} bps\n'
            f'  Home position: {[round(v, 3) for v in self._home_pos]} rad\n'
            f'  Home tolerance: {self._home_tol} rad  timeout: {self._home_tmo} s'
        )

        # ------------------------------------------------------------------ #
        # Homing — runs before spin(), safe to block here
        # ------------------------------------------------------------------ #
        self._go_home()

    # ---------------------------------------------------------------------- #
    # Homing
    # ---------------------------------------------------------------------- #

    def _go_home(self) -> None:
        self._arm_state = ArmStatus.HOMING
        self.get_logger().info('Homing: moving all joints to home position...')

        for i, name in enumerate(JOINT_NAMES):
            try:
                self.bus.control_mit(
                    name,
                    position=self._home_pos[i],
                    kp=self.kp[i],
                    kd=self.kd[i],
                    velocity=0.0,
                    torque=0.0,
                )
                self.bus.read_operation_frame(name)
            except Exception as exc:
                self.get_logger().error(f'Homing command failed for {name}: {exc}')

        deadline = time.monotonic() + self._home_tmo
        poll_interval = 0.05

        while time.monotonic() < deadline:
            time.sleep(poll_interval)

            errors = []
            all_ok = True
            for i, name in enumerate(JOINT_NAMES):
                try:
                    pos, _vel, _trq, _temp = self.bus.read_operation_frame(name)
                    err = abs(pos - self._home_pos[i])
                    errors.append(err)
                    if err > self._home_tol:
                        all_ok = False
                except Exception as exc:
                    self.get_logger().error(
                        f'Homing feedback read failed for {name}: {exc}')
                    all_ok = False
                    errors.append(float('inf'))

            max_err = max(errors) if errors else float('inf')
            self.get_logger().info(
                f'Homing: max joint error = {math.degrees(max_err):.2f} deg',
                throttle_duration_sec=1.0,
            )

            if all_ok:
                self.get_logger().info(
                    f'Homing complete — all joints within '
                    f'{math.degrees(self._home_tol):.1f} deg. '
                    'Ready to accept Simulink commands.'
                )
                self._ready = True
                self._arm_state = ArmStatus.READY
                return

        self.get_logger().warn(
            f'Homing timed out after {self._home_tmo} s — proceeding anyway.'
        )
        self._ready = True
        self._arm_state = ArmStatus.READY

    # ---------------------------------------------------------------------- #
    # Helpers
    # ---------------------------------------------------------------------- #

    def _clamp_and_send(self, positions, velocities, kp_list, kd_list, torques) -> None:
        """Clamp positions to joint limits and send MIT commands to all joints."""
        self._last_cmd_time = time.monotonic()
        for i, name in enumerate(JOINT_NAMES):
            clamped = max(self.jmin[i], min(self.jmax[i], positions[i]))
            if abs(clamped - positions[i]) > 1e-6:
                self.get_logger().warn(
                    f'{name}: {positions[i]:.3f} rad clamped to {clamped:.3f} rad'
                )
            try:
                self.bus.control_mit(
                    name,
                    position=clamped,
                    kp=kp_list[i],
                    kd=kd_list[i],
                    velocity=velocities[i],
                    torque=torques[i],
                )
                self.bus.read_operation_frame(name)
            except Exception as exc:
                self.get_logger().error(f'{name} command failed: {exc}')

    # ---------------------------------------------------------------------- #
    # Command callbacks
    # ---------------------------------------------------------------------- #

    def _joint_angles_cb(self, msg: Float64MultiArray) -> None:
        """Simple position command — uses YAML kp/kd, no feedforward."""
        if not self._ready:
            self.get_logger().warn('Command ignored — homing not finished',
                                   throttle_duration_sec=1.0)
            return
        data = list(msg.data)
        if len(data) != NUM_JOINTS:
            self.get_logger().warn(
                f'Expected {NUM_JOINTS} values, got {len(data)} — ignoring')
            return
        self._clamp_and_send(
            positions=data,
            velocities=[0.0] * NUM_JOINTS,
            kp_list=self.kp,
            kd_list=self.kd,
            torques=[0.0] * NUM_JOINTS,
        )

    def _joint_command_cb(self, msg: JointCommand) -> None:
        """Full MIT command — kp/kd from message; falls back to YAML if zero."""
        if not self._ready:
            self.get_logger().warn('Command ignored — homing not finished',
                                   throttle_duration_sec=1.0)
            return
        # Use message gains if non-zero, otherwise keep YAML defaults
        kp = [msg.kp[i] if msg.kp[i] > 0.0 else self.kp[i] for i in range(NUM_JOINTS)]
        kd = [msg.kd[i] if msg.kd[i] > 0.0 else self.kd[i] for i in range(NUM_JOINTS)]
        self._clamp_and_send(
            positions=list(msg.position),
            velocities=list(msg.velocity),
            kp_list=kp,
            kd_list=kd,
            torques=list(msg.torque),
        )

    # ---------------------------------------------------------------------- #
    # Watchdog + ArmStatus publisher (2 Hz)
    # ---------------------------------------------------------------------- #

    def _watchdog_and_status(self) -> None:
        simulink_active = False
        if self._last_cmd_time > 0.0:
            age = time.monotonic() - self._last_cmd_time
            simulink_active = age <= self._watchdog_sec
            if not simulink_active and self._ready:
                self.get_logger().warn(
                    f'No Simulink command for {age:.1f} s — motors holding position',
                    throttle_duration_sec=2.0,
                )

        status = ArmStatus()
        status.header.stamp = self.get_clock().now().to_msg()
        status.state = self._arm_state
        status.homing_done = self._ready
        status.simulink_active = simulink_active
        status.joint_fault = self._joint_fault
        status.max_temperature = 0.0   # populated by feedback node via CAN notifier
        self._status_pub.publish(status)

    # ---------------------------------------------------------------------- #
    # Cleanup
    # ---------------------------------------------------------------------- #

    def shutdown(self) -> None:
        self.get_logger().info('Shutting down — releasing motors')
        for i, name in enumerate(JOINT_NAMES):
            try:
                self.bus.control_mit(name, position=0.0, kp=0.0, kd=self.kd[i],
                                     velocity=0.0, torque=0.0)
            except Exception as exc:
                self.get_logger().error(f'Failed to release {name}: {exc}')
        time.sleep(0.1)
        try:
            self.bus.disconnect(disable_torque=True)
        except Exception as exc:
            self.get_logger().error(f'Bus disconnect failed: {exc}')

    def destroy_node(self) -> None:
        self.shutdown()
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = SimulinkBridgeNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
