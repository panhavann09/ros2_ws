import rclpy
from rclpy.node import Node

from arm_msgs.msg import JointAngles


class JointAnglesSubscriber(Node):

    def __init__(self):
        super().__init__('joint_angles_subscriber')
        self.subscription = self.create_subscription(
            JointAngles,
            'joint_angles',
            self.listener_callback,
            10)

    def listener_callback(self, msg):
        joints = [msg.joint1, msg.joint2, msg.joint3,
                  msg.joint4, msg.joint5, msg.joint6, msg.joint7]
        self.get_logger().info(f'Joint angles: {joints}')


def main(args=None):
    rclpy.init(args=args)
    node = JointAnglesSubscriber()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
