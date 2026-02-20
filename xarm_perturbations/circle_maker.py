#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import PointStamped
import math, time

class CircleMakerNode(Node):
    def __init__(self):
        super().__init__('circle_maker')
        self.declare_parameter('radius', 0.06)
        self.declare_parameter('frequency', 0.05)
        self.declare_parameter('center_x', 0.25)
        self.declare_parameter('center_y', 0.0)
        self.declare_parameter('center_z', 0.25)
        self.pub = self.create_publisher(PointStamped, '/desired_pose', 10)
        self.timer = self.create_timer(0.02, self.cb)
        self.t0 = time.time()
        self.get_logger().info('CircleMaker iniciado')

    def cb(self):
        t = time.time() - self.t0
        r = self.get_parameter('radius').value
        f = self.get_parameter('frequency').value
        a = 2.0 * math.pi * f * t
        msg = PointStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'link_base'
        msg.point.x = self.get_parameter('center_x').value + r * math.cos(a)
        msg.point.y = self.get_parameter('center_y').value
        msg.point.z = self.get_parameter('center_z').value + r * math.sin(a)
        self.pub.publish(msg)

def main(args=None):
    rclpy.init(args=args)
    node = CircleMakerNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
