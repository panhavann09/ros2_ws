#!/usr/bin/env python3
"""
joint_state_feedback_node.py
Passive CAN listener that decodes RobStride motor status frames and publishes
sensor_msgs/JointState.

This node never writes to the CAN bus. It runs a can.Notifier in a background
thread that captures every OPERATION_STATUS reply the motors broadcast — whether
triggered by simulink_bridge_node commands or any other node on the bus.

Topics published:
  /simulink/joint_states   sensor_msgs/JointState   (Simulink Subscribe block)
  /joint_states            sensor_msgs/JointState   (standard ROS 2 / RViz)
"""

import struct

import can
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
from arm_msgs.msg import JointFeedback

from .can_setup import setup_can_interface
from .robstride_dynamics.table import (
    MODEL_MIT_POSITION_TABLE,
    MODEL_MIT_VELOCITY_TABLE,
    MODEL_MIT_TORQUE_TABLE,
)

NUM_JOINTS  = 7
JOINT_NAMES = [f'joint{i + 1}' for i in range(NUM_JOINTS)]

_OPERATION_STATUS = 2   # CommunicationType.OPERATION_STATUS


class JointStateFeedbackNode(Node, can.Listener):

    def __init__(self):
        Node.__init__(self, 'joint_state_feedback')

        # ------------------------------------------------------------------ #
        # Parameters
        # ------------------------------------------------------------------ #
        self.declare_parameter('can_channel', 'can0')
        self.declare_parameter('can_bitrate', 1_000_000)
        self.declare_parameter('motor_ids', [1, 2, 3, 4, 5, 6, 7])
        self.declare_parameter('motor_models', ['rs-00'] * NUM_JOINTS)
        self.declare_parameter('joint_directions', [1] * NUM_JOINTS)
        self.declare_parameter('joint_homing_offsets', [0.0] * NUM_JOINTS)
        self.declare_parameter('feedback_rate_hz', 50.0)

        motor_ids    = list(self.get_parameter('motor_ids').value)
        motor_models = list(self.get_parameter('motor_models').value)
        directions   = list(self.get_parameter('joint_directions').value)
        offsets      = list(self.get_parameter('joint_homing_offsets').value)
        feedback_hz  = float(self.get_parameter('feedback_rate_hz').value)
        can_channel  = self.get_parameter('can_channel').value
        can_bitrate  = int(self.get_parameter('can_bitrate').value)

        for param_name, lst in (
            ('motor_ids', motor_ids), ('motor_models', motor_models),
            ('joint_directions', directions), ('joint_homing_offsets', offsets),
        ):
            if len(lst) != NUM_JOINTS:
                raise ValueError(f"Parameter '{param_name}' must have exactly {NUM_JOINTS} entries")

        # ------------------------------------------------------------------ #
        # Per-motor lookup (keyed by CAN device ID)
        # ------------------------------------------------------------------ #
        self._id_to_idx   = {mid: i for i, mid in enumerate(motor_ids)}
        self._id_to_model = {mid: model for mid, model in zip(motor_ids, motor_models)}
        self._directions  = list(directions)
        self._offsets     = list(offsets)

        # Latest decoded state (written by Notifier thread, read by timer)
        self._positions    = [float('nan')] * NUM_JOINTS
        self._velocities   = [float('nan')] * NUM_JOINTS
        self._efforts      = [float('nan')] * NUM_JOINTS
        self._temperatures = [0.0] * NUM_JOINTS

        # ------------------------------------------------------------------ #
        # CAN — passive, never sends anything
        # ------------------------------------------------------------------ #
        if not setup_can_interface(can_channel, can_bitrate):
            raise RuntimeError(f"Could not bring up CAN interface '{can_channel}'")

        self._can_bus = can.interface.Bus(
            can_channel, interface='socketcan', bitrate=can_bitrate
        )
        self._notifier = can.Notifier(self._can_bus, [self])

        # ------------------------------------------------------------------ #
        # Publishers
        # ------------------------------------------------------------------ #
        self._pub_simulink  = self.create_publisher(
            JointState, '/simulink/joint_states', 10
        )
        self._pub_standard  = self.create_publisher(
            JointState, '/joint_states', 10
        )
        self._pub_feedback  = self.create_publisher(
            JointFeedback, '/simulink/joint_feedback', 10
        )
        self.create_timer(1.0 / feedback_hz, self._publish)

        self.get_logger().info(
            f'JointStateFeedbackNode ready | CAN={can_channel} (passive)\n'
            f'  /simulink/joint_states   at {feedback_hz:.0f} Hz\n'
            f'  /simulink/joint_feedback at {feedback_hz:.0f} Hz\n'
            f'  /joint_states            at {feedback_hz:.0f} Hz'
        )

    # ---------------------------------------------------------------------- #
    # can.Listener — runs in Notifier background thread
    # ---------------------------------------------------------------------- #

    def on_message_received(self, msg: can.Message) -> None:
        if not msg.is_extended_id or len(msg.data) < 8:
            return

        comm_type = (msg.arbitration_id >> 24) & 0x1F
        device_id = msg.arbitration_id & 0xFF

        if comm_type != _OPERATION_STATUS:
            return
        if device_id not in self._id_to_idx:
            return

        idx   = self._id_to_idx[device_id]
        model = self._id_to_model[device_id]

        try:
            pos_u16, vel_u16, trq_u16, _temp = struct.unpack('>HHHH', msg.data)
        except struct.error:
            return

        raw_pos  = (float(pos_u16)  / 0x7FFF - 1.0) * MODEL_MIT_POSITION_TABLE[model]
        raw_vel  = (float(vel_u16)  / 0x7FFF - 1.0) * MODEL_MIT_VELOCITY_TABLE[model]
        raw_trq  = (float(trq_u16)  / 0x7FFF - 1.0) * MODEL_MIT_TORQUE_TABLE[model]
        temp_deg = float(_temp) * 0.1

        # Apply calibration (mirrors RobstrideBus.read_operation_frame)
        d = self._directions[idx]
        o = self._offsets[idx]
        self._positions[idx]    = (raw_pos - o) * d
        self._velocities[idx]   = raw_vel * d
        self._efforts[idx]      = raw_trq * d
        self._temperatures[idx] = temp_deg

    def on_error(self, exc: Exception) -> None:
        self.get_logger().error(f'CAN error in feedback listener: {exc}',
                                throttle_duration_sec=2.0)

    # ---------------------------------------------------------------------- #
    # Timer — publish latest snapshot at fixed rate
    # ---------------------------------------------------------------------- #

    def _publish(self) -> None:
        now = self.get_clock().now().to_msg()

        # Snapshot — list copy is atomic under CPython GIL
        positions    = list(self._positions)
        velocities   = list(self._velocities)
        efforts      = list(self._efforts)
        temperatures = list(self._temperatures)

        # sensor_msgs/JointState  (standard + Simulink Subscribe block)
        js = JointState()
        js.header.stamp = now
        js.name     = JOINT_NAMES
        js.position = positions
        js.velocity = velocities
        js.effort   = efforts
        self._pub_simulink.publish(js)
        self._pub_standard.publish(js)

        # arm_msgs/JointFeedback  (fixed-size arrays + temperature for Simulink)
        jf = JointFeedback()
        jf.header.stamp  = now
        jf.position      = positions
        jf.velocity      = velocities
        jf.effort        = efforts
        jf.temperature   = [float(t) for t in temperatures]
        self._pub_feedback.publish(jf)

    # ---------------------------------------------------------------------- #
    # Cleanup
    # ---------------------------------------------------------------------- #

    def destroy_node(self) -> None:
        self._notifier.stop()
        self._can_bus.shutdown()
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = JointStateFeedbackNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
