#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import TwistStamped
import math, random, time

class PerturbationInjectorNode(Node):
    def __init__(self):
        super().__init__('perturbation_injector')
        self.declare_parameter('enabled', True)
        self.declare_parameter('mode', 'sine')
        self.declare_parameter('sine_freq_hz', 1.0)
        self.declare_parameter('sine_amp_linear', 0.01)
        self.declare_parameter('sine_axis', 'z')
        self.declare_parameter('gauss_std_linear', 0.01)
        self.declare_parameter('gauss_axis', 'z')
        self.pub = self.create_publisher(TwistStamped, '/servo_server/delta_twist_cmds', 10)
        self.sub = self.create_subscription(TwistStamped, '/controller_output', self.cb, 10)
        self.t0 = time.time()
        self.get_logger().info('PerturbationInjector iniciado')

    def cb(self, msg):
        if not self.get_parameter('enabled').value:
            self.pub.publish(msg)
            return
        t = time.time() - self.t0
        mode = self.get_parameter('mode').value
        if mode == 'sine':
            freq = self.get_parameter('sine_freq_hz').value
            amp = self.get_parameter('sine_amp_linear').value
            perturb = amp * math.sin(2.0 * math.pi * freq * t)
            axis = self.get_parameter('sine_axis').value
        else:
            perturb = random.gauss(0.0, self.get_parameter('gauss_std_linear').value)
            axis = self.get_parameter('gauss_axis').value
        out = TwistStamped()
        out.header = msg.header
        out.twist = msg.twist
        if axis == 'x': out.twist.linear.x += perturb
        elif axis == 'y': out.twist.linear.y += perturb
        elif axis == 'z': out.twist.linear.z += perturb
        self.pub.publish(out)

def main(args=None):
    rclpy.init(args=args)
    node = PerturbationInjectorNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
