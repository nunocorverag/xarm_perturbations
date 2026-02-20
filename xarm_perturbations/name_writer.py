#!/usr/bin/env python3

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import TwistStamped
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint
from builtin_interfaces.msg import Duration
import math
import time


LETTERS = {
    'G': [[(0.5, 0.8), (0.3, 1.0), (0.1, 1.0), (0.0, 0.8),
        (0.0, 0.2), (0.1, 0.0), (0.3, 0.0), (0.5, 0.2),
        (0.5, 0.5), (0.25, 0.5)]],
    'U': [[(0.0, 1.0), (0.0, 0.2), (0.1, 0.0), (0.3, 0.0), (0.4, 0.2), (0.4, 1.0)]],
    'S': [[(0.4, 0.85), (0.3, 1.0), (0.1, 1.0), (0.0, 0.85),
        (0.0, 0.6), (0.2, 0.5), (0.4, 0.4),
        (0.4, 0.15), (0.3, 0.0), (0.1, 0.0), (0.0, 0.15)]],
    'J': [[(0.3, 1.0), (0.3, 0.2), (0.2, 0.0), (0.1, 0.0), (0.0, 0.15)]],
    'E': [[(0.4, 1.0), (0.0, 1.0), (0.0, 0.5), (0.3, 0.5)],
        [(0.0, 0.5), (0.0, 0.0), (0.4, 0.0)]],
    'L': [[(0.0, 1.0), (0.0, 0.0), (0.4, 0.0)]],
    'I': [[(0.1, 1.0), (0.3, 1.0)],
        [(0.2, 1.0), (0.2, 0.0)],
        [(0.1, 0.0), (0.3, 0.0)]],
    'A': [[(0.0, 0.0), (0.25, 1.0), (0.5, 0.0)],
        [(0.1, 0.4), (0.4, 0.4)]],
    'R': [[(0.0, 0.0), (0.0, 1.0)],
        [(0.0, 1.0), (0.35, 1.0), (0.4, 0.8), (0.35, 0.5), (0.0, 0.5)],
        [(0.15, 0.5), (0.4, 0.0)]],
    'M': [[(0.0, 0.0), (0.0, 1.0), (0.25, 0.5), (0.5, 1.0), (0.5, 0.0)]],
    'N': [[(0.0, 0.0), (0.0, 1.0), (0.4, 0.0), (0.4, 1.0)]],
    'D': [[(0.0, 0.0), (0.0, 1.0)],
        [(0.0, 1.0), (0.3, 1.0), (0.5, 0.8), (0.5, 0.2), (0.3, 0.0), (0.0, 0.0)]],
    'O': [[(0.25, 0.0), (0.0, 0.2), (0.0, 0.8), (0.25, 1.0),
        (0.5, 0.8), (0.5, 0.2), (0.25, 0.0)]],
}

NAMES = {
    'GUS':     ['G', 'U', 'S'],
    'JESS':    ['J', 'E', 'S', 'S'],
    'LUIS':    ['L', 'U', 'I', 'S'],
    'ARMANDO': ['A', 'R', 'M', 'A', 'N', 'D', 'O'],
}


def interpolate(p1, p2, steps=8):
    return [(p1[0] + i/steps*(p2[0]-p1[0]),
            p1[1] + i/steps*(p2[1]-p1[1])) for i in range(steps+1)]


def build_trajectory(names_list, scale=0.025, letter_gap=0.010, name_gap=0.020):
    traj = []
    cursor = 0.0
    for name in names_list:
        letters = NAMES.get(name.upper(), [])
        for letter in letters:
            strokes = LETTERS.get(letter, [])
            for stroke in strokes:
                if not stroke:
                    continue
                traj.append((cursor + stroke[0][0]*scale, stroke[0][1]*scale, False))
                for i in range(len(stroke)-1):
                    for pt in interpolate(stroke[i], stroke[i+1], steps=8):
                        traj.append((cursor + pt[0]*scale, pt[1]*scale, True))
            cursor += 0.5*scale + letter_gap
        cursor += name_gap
    return traj

#Genera imagen PNG mostrando los trazos pen-down.
def save_trajectory_plot(trajectory, output_path='/tmp/nombres_trazados.png'):
    try:
        import matplotlib
        matplotlib.use('Agg')
        import matplotlib.pyplot as plt

        fig, ax = plt.subplots(figsize=(14, 4))
        ax.set_facecolor('#1a1a2e')
        fig.patch.set_facecolor('#1a1a2e')

        seg_y, seg_z = [], []
        for i, (y, z, pen_down) in enumerate(trajectory):
            if pen_down:
                seg_y.append(y * 100)
                seg_z.append(z * 100)
            else:
                if seg_y:
                    ax.plot(seg_y, seg_z, color='#00d4ff', linewidth=2.0)
                seg_y, seg_z = [], []
        if seg_y:
            ax.plot(seg_y, seg_z, color='#00d4ff', linewidth=2.0)

        ax.set_xlabel('Y — lateral (cm)', color='white')
        ax.set_ylabel('Z — altura (cm)', color='white')
        ax.set_title('Trayectoria trazada: GUS  JESS  LUIS  ARMANDO',
                    color='white', fontsize=13, pad=12)
        ax.tick_params(colors='white')
        ax.spines['bottom'].set_color('gray')
        ax.spines['left'].set_color('gray')
        ax.spines['top'].set_visible(False)
        ax.spines['right'].set_visible(False)
        ax.set_aspect('equal')
        ax.grid(True, color='gray', alpha=0.2)

        plt.tight_layout()
        plt.savefig(output_path, dpi=150, bbox_inches='tight',
                    facecolor=fig.get_facecolor())
        plt.close()
        return True
    except Exception as e:
        return False


class NameWriterNode(Node):
    def __init__(self):
        super().__init__('name_writer')

        self.declare_parameter('speed', 0.012)
        self.declare_parameter('fast_speed', 0.025)
        self.declare_parameter('letter_scale', 0.025)
        self.declare_parameter('letter_gap', 0.008)
        self.declare_parameter('name_gap', 0.015)
        self.declare_parameter('frame_id', 'link_base')
        self.declare_parameter('names', ['GUS', 'JESS', 'LUIS', 'ARMANDO'])
        self.declare_parameter('loop', False)
        self.declare_parameter('wait_time', 6.0)
        self.declare_parameter('publish_rate', 50.0)
        self.declare_parameter('plot_output', '/tmp/nombres_trazados.png')

        self.pub = self.create_publisher(
            TwistStamped, '/servo_server/delta_twist_cmds', 10)
        self.joint_pub = self.create_publisher(
            JointTrajectory, '/lite6_traj_controller/joint_trajectory', 10)

        rate = self.get_parameter('publish_rate').value
        self.timer = self.create_timer(1.0 / rate, self.timer_callback)

        self.trajectory = []
        self.traj_index = 0
        self.current_y = 0.0
        self.current_z = 0.0
        self.done = False
        self.initialized = False
        self.start_time = time.time()

        self.get_logger().info('NameWriter iniciado. Moviendo a posición segura...')
        self._move_to_safe_position()

    def _move_to_safe_position(self):
        msg = JointTrajectory()
        msg.joint_names = ['joint1', 'joint2', 'joint3', 'joint4', 'joint5', 'joint6']
        pt = JointTrajectoryPoint()
        pt.positions = [0.0, -0.5, 0.5, 0.0, 1.0, 0.0]
        pt.time_from_start = Duration(sec=4)
        msg.points = [pt]
        for _ in range(10):
            self.joint_pub.publish(msg)
        self.get_logger().info('Posición segura enviada. Esperando 6s...')

    def _build(self):
        names = self.get_parameter('names').value
        scale = self.get_parameter('letter_scale').value
        gap = self.get_parameter('letter_gap').value
        ngap = self.get_parameter('name_gap').value
        self.trajectory = build_trajectory(names, scale, gap, ngap)
        self.get_logger().info(
            f'Trayectoria: {len(self.trajectory)} puntos | Escala: {scale*100:.1f}cm/unidad')

    def timer_callback(self):
        now = time.time()
        wait = self.get_parameter('wait_time').value

        if now - self.start_time < wait:
            self._pub_zero()
            return

        if not self.initialized:
            self._build()
            self.initialized = True
            self.get_logger().info('¡Iniciando trazado!')
            return

        if self.done:
            self._pub_zero()
            if self.get_parameter('loop').value:
                self.traj_index = 0
                self.current_y = 0.0
                self.current_z = 0.0
                self.done = False
                self.get_logger().info('Reiniciando...')
            return

        if self.traj_index >= len(self.trajectory):
            self.done = True
            self.get_logger().info('¡Trayectoria completada!')
            out = self.get_parameter('plot_output').value
            ok = save_trajectory_plot(self.trajectory, out)
            if ok:
                self.get_logger().info(f'✓ Imagen guardada en: {out}')
                self.get_logger().info(f'  Cópiala con: cp {out} ~/dev_ws/')
            else:
                self.get_logger().warn('No se pudo guardar la imagen (matplotlib no disponible)')
            return

        target_y, target_z, pen_down = self.trajectory[self.traj_index]

        err_y = target_y - self.current_y
        err_z = target_z - self.current_z
        dist = math.sqrt(err_y**2 + err_z**2)

        if dist < 0.003:
            self.traj_index += 1
            return

        speed = (self.get_parameter('speed').value if pen_down
                else self.get_parameter('fast_speed').value)

        factor = min(speed, dist * 4.0) / dist
        vy = err_y * factor
        vz = err_z * factor

        dt = 1.0 / self.get_parameter('publish_rate').value
        self.current_y += vy * dt
        self.current_z += vz * dt

        msg = TwistStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = self.get_parameter('frame_id').value
        msg.twist.linear.x = 0.0
        msg.twist.linear.y = vy
        msg.twist.linear.z = vz
        self.pub.publish(msg)

        if self.traj_index % 100 == 0:
            pct = int(100 * self.traj_index / len(self.trajectory))
            self.get_logger().info(
                f'[{pct}%] {self.traj_index}/{len(self.trajectory)} '
                f'{"trazo" if pen_down else "repos"} '
                f'target=({target_y:.3f}, {target_z:.3f})')

    def _pub_zero(self):
        msg = TwistStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = self.get_parameter('frame_id').value
        self.pub.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = NameWriterNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        if node.trajectory:
            out = node.get_parameter('plot_output').value
            ok = save_trajectory_plot(node.trajectory, out)
            if ok:
                node.get_logger().info(f'Imagen guardada en: {out}')
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()