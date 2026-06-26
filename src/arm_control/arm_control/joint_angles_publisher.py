import math

import rclpy
from rclpy.node import Node

from arm_msgs.msg import JointAngles


class JointAnglesPublisher(Node):

    def __init__(self):
        super().__init__('joint_angles_publisher')
        self.publisher_ = self.create_publisher(JointAngles, 'joint_angles', 10)
        self.timer = self.create_timer(0.1, self.timer_callback)
        self.t = 0.0

    def timer_callback(self):
        msg = JointAngles()
        msg.header.stamp = self.get_clock().now().to_msg()
        joints = [math.sin(self.t + i * math.pi / 7) for i in range(7)]
        (msg.joint1, msg.joint2, msg.joint3, msg.joint4,
         msg.joint5, msg.joint6, msg.joint7) = joints
        self.publisher_.publish(msg)
        self.t += 0.1


def main(args=None):
    rclpy.init(args=args)
    node = JointAnglesPublisher()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
