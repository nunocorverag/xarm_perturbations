#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import TwistStamped, PointStamped
from std_msgs.msg import Float64MultiArray
import tf2_ros, math, time

class PositionControllerNode(Node):
    def __init__(self):
        super().__init__('position_controller')
        self.declare_parameter('kp', [2.5, 2.5, 2.5])
        self.declare_parameter('kd', [0.6, 0.6, 0.6])
        self.declare_parameter('ki', [0.0, 0.0, 0.0])
        self.declare_parameter('max_speed', 0.10)
        self.declare_parameter('frame_id', 'link_base')
        self.declare_parameter('eef_frame', 'link_eef')
        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)
        self.pub = self.create_publisher(TwistStamped, '/servo_server/delta_twist_cmds', 10)
        self.err_pub = self.create_publisher(Float64MultiArray, '/controller_error', 10)
        self.desired = None
        self.sub = self.create_subscription(PointStamped, '/desired_pose', self.des_cb, 10)
        self.prev_error = [0.0, 0.0, 0.0]
        self.integral = [0.0, 0.0, 0.0]
        self.prev_time = time.time()
        self.timer = self.create_timer(0.02, self.loop)
        self.get_logger().info('PositionController iniciado')

    def des_cb(self, msg):
        self.desired = msg

    def loop(self):
        if self.desired is None:
            return
        try:
            tf = self.tf_buffer.lookup_transform(
                self.get_parameter('frame_id').value,
                self.get_parameter('eef_frame').value,
                rclpy.time.Time(),
                timeout=rclpy.duration.Duration(seconds=0.05))
        except Exception:
            return
        curr = [tf.transform.translation.x, tf.transform.translation.y, tf.transform.translation.z]
        des = [self.desired.point.x, self.desired.point.y, self.desired.point.z]
        now = time.time()
        dt = max(now - self.prev_time, 1e-6)
        self.prev_time = now
        kp = self.get_parameter('kp').value
        kd = self.get_parameter('kd').value
        ki = self.get_parameter('ki').value
        cmd = [0.0, 0.0, 0.0]
        error = [des[i] - curr[i] for i in range(3)]
        for i in range(3):
            self.integral[i] = max(-0.05, min(0.05, self.integral[i] + error[i] * dt))
            de = (error[i] - self.prev_error[i]) / dt
            cmd[i] = kp[i]*error[i] + ki[i]*self.integral[i] + kd[i]*de
            self.prev_error[i] = error[i]
        speed = math.sqrt(sum(v**2 for v in cmd))
        max_v = self.get_parameter('max_speed').value
        if speed > max_v:
            cmd = [v * max_v / speed for v in cmd]
        msg = TwistStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = self.get_parameter('frame_id').value
        msg.twist.linear.x = cmd[0]
        msg.twist.linear.y = cmd[1]
        msg.twist.linear.z = cmd[2]
        self.pub.publish(msg)
        err_msg = Float64MultiArray()
        err_msg.data = error + [math.sqrt(sum(e**2 for e in error))]
        self.err_pub.publish(err_msg)

def main(args=None):
    rclpy.init(args=args)
    node = PositionControllerNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
