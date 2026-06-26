import struct
import time

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState

from arm_msgs.msg import JointAngles
from .can_setup import setup_can_interface
from .robstride_dynamics import RobstrideBus, Motor, ParameterType, CommunicationType

JOINT_NAMES = [f'joint{i + 1}' for i in range(7)]


def _set_mit_mode(bus: RobstrideBus, motor_name: str):
    # Mirrors the proven delta-robot sequence: write MODE=0 (MIT) via a raw
    # transmit and skip waiting for the status reply, since requesting one
    # here intermittently timed out on that rig.
    param_id, _dtype, _name = ParameterType.MODE
    value_buffer = struct.pack('<bBH', 0, 0, 0)
    data = struct.pack('<HH', param_id, 0x00) + value_buffer
    bus.transmit(CommunicationType.WRITE_PARAMETER, bus.host_id, bus.motors[motor_name].id, data)
    time.sleep(0.1)


class RobstrideCanDriver(Node):

    def __init__(self):
        super().__init__('robstride_can_driver')

        self.declare_parameter('can_channel', 'can0')
        self.declare_parameter('can_bitrate', 1_000_000)
        self.declare_parameter('host_can_id', 0xFF)
        self.declare_parameter('motor_ids', [1, 2, 3, 4, 5, 6, 7])
        self.declare_parameter('motor_models', ['rs-00'] * 7)
        self.declare_parameter('joint_directions', [1] * 7)
        self.declare_parameter('joint_homing_offsets', [0.0] * 7)
        self.declare_parameter('kp', [30.0] * 7)
        self.declare_parameter('kd', [5.0] * 7)

        motor_ids = list(self.get_parameter('motor_ids').value)
        motor_models = list(self.get_parameter('motor_models').value)
        directions = list(self.get_parameter('joint_directions').value)
        homing_offsets = list(self.get_parameter('joint_homing_offsets').value)
        self.kp = list(self.get_parameter('kp').value)
        self.kd = list(self.get_parameter('kd').value)

        if not all(len(lst) == 7 for lst in (motor_ids, motor_models, directions,
                                              homing_offsets, self.kp, self.kd)):
            raise ValueError('motor_ids, motor_models, joint_directions, joint_homing_offsets, '
                              'kp, and kd must each list exactly 7 entries, one per joint')

        self.joint_names = JOINT_NAMES
        motors = {name: Motor(id=motor_id, model=model)
                  for name, motor_id, model in zip(self.joint_names, motor_ids, motor_models)}
        calibration = {name: {'direction': direction, 'homing_offset': offset}
                       for name, direction, offset in zip(self.joint_names, directions, homing_offsets)}

        can_channel = self.get_parameter('can_channel').value
        can_bitrate = self.get_parameter('can_bitrate').value

        if not setup_can_interface(can_channel, can_bitrate):
            raise RuntimeError(f"Could not bring up CAN interface '{can_channel}'")

        self.bus = RobstrideBus(can_channel, motors, calibration, bitrate=can_bitrate)
        self.bus.host_id = self.get_parameter('host_can_id').value
        self.bus.connect(handshake=True)

        for name in self.joint_names:
            try:
                self.bus.enable(name)
                time.sleep(0.5)
                _set_mit_mode(self.bus, name)
                self.get_logger().info(f'{name} (motor {motors[name].id}) ready (MIT mode)')
            except Exception as exc:
                self.get_logger().error(f'Failed to configure {name}: {exc}')

        self.joint_state_pub = self.create_publisher(JointState, 'joint_states', 10)
        self.subscription = self.create_subscription(
            JointAngles, 'joint_angles', self._joint_angles_callback, 10)

    def _joint_angles_callback(self, msg):
        targets = [msg.joint1, msg.joint2, msg.joint3, msg.joint4,
                   msg.joint5, msg.joint6, msg.joint7]

        joint_state = JointState()
        joint_state.header.stamp = self.get_clock().now().to_msg()
        joint_state.name = self.joint_names

        positions, velocities, efforts = [], [], []
        for i, (name, target) in enumerate(zip(self.joint_names, targets)):
            try:
                self.bus.control_mit(name, position=target, kp=self.kp[i], kd=self.kd[i],
                                      velocity=0.0, torque=0.0)
                pos, vel, trq, _temp = self.bus.read_operation_frame(name)
                positions.append(pos)
                velocities.append(vel)
                efforts.append(trq)
            except Exception as exc:
                self.get_logger().error(f'{name} command failed: {exc}')
                positions.append(float('nan'))
                velocities.append(float('nan'))
                efforts.append(float('nan'))

        joint_state.position = positions
        joint_state.velocity = velocities
        joint_state.effort = efforts
        self.joint_state_pub.publish(joint_state)

    def shutdown(self):
        for i, name in enumerate(self.joint_names):
            try:
                self.bus.control_mit(name, position=0.0, kp=0.0, kd=self.kd[i],
                                      velocity=0.0, torque=0.0)
            except Exception as exc:
                self.get_logger().error(f'Failed to release {name}: {exc}')
        time.sleep(0.1)
        try:
            self.bus.disconnect(disable_torque=True)
        except Exception as exc:
            self.get_logger().error(f'Failed to disconnect bus: {exc}')


def main(args=None):
    rclpy.init(args=args)
    node = RobstrideCanDriver()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.shutdown()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
