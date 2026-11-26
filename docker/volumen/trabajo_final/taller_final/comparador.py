"""Compara la posicion reportada de un objeto con la pose actual del robot."""
import json
import math

import rclpy
from nav_msgs.msg import Odometry
from rclpy.node import Node
from std_msgs.msg import String, Float64
from geometry_msgs.msg import Pose, PoseArray, Quaternion


class Comparador(Node):
    def __init__(self):
        super().__init__('comparador_objetos')
        self.pose = None

        # Puede configurarse por linea de comandos como:
        # --ros-args -p poses:="['[1.0, 2.0]', '[3.0, 4.0]']"
        self.declare_parameter('poses', [''])
        self.declare_parameter('tolerance', 0.10)
        self.expected_poses = self._get_expected_poses()
        self.tolerance = float(self.get_parameter('tolerance').value)
        if not self.expected_poses:
            self.get_logger().warning('No hay poses esperadas configuradas.')
        else:
            self.get_logger().info(f'Poses esperadas: {self.expected_poses}')
            self.get_logger().info(f'Tolerancia: {self.tolerance}')

        self.result_pub = self.create_publisher(String, '/comparacion_objetos', 10)
        self.precision_pub = self.create_publisher(Float64, '/precision_detecciones', 10)
        self.create_subscription(Pose, '/objetos_detectados', self.report_callback, 10)
        self.create_subscription(Odometry, '/odom', self.odom_callback, 10)

    def odom_callback(self, msg):
        self.pose = msg.pose.pose

    def _get_expected_poses(self):
        """Lee poses como JSON/pares o como numeros separados por parejas."""
        value = self.get_parameter('poses').value

        if isinstance(value, str):
            try:
                value = json.loads(value)
            except json.JSONDecodeError:
                value = []

        poses = []
        if not isinstance(value, (list, tuple)):
            return poses

        for item in value:
            if isinstance(item, str):
                try:
                    item = json.loads(item)
                except json.JSONDecodeError:
                    parts = [p.strip() for p in item.split(',')]
                    if len(parts) >= 2:
                        try:
                            item = [float(parts[0]), float(parts[1])]
                        except ValueError:
                            continue

            if isinstance(item, dict):
                try:
                    poses.append((float(item['x']), float(item['y']),
                                  float(item.get('z', 0.0))))
                except (KeyError, TypeError, ValueError):
                    continue
            elif isinstance(item, (list, tuple)):
                if len(item) >= 2:
                    try:
                        poses.append((float(item[0]), float(item[1]),
                                      float(item[2]) if len(item) > 2 else 0.0))
                    except (TypeError, ValueError):
                        continue
            elif isinstance(item, (int, float)):
                # Lista numerica aplanada: [x1, y1, x2, y2, ...]
                pass

        # Aplanado, que tambien acepta --ros-args -p poses:='[1.0,2.0,3.0,4.0]'
        if not poses and len(value) >= 2:
            for i in range(0, len(value) - 1, 2):
                try:
                    poses.append((float(value[i]), float(value[i + 1]), 0.0))
                except (TypeError, ValueError):
                    continue

        return poses

    def report_callback(self, obj_pose):
        if obj_pose is None:
            return
        self.get_logger().info(f'Poses esperadas: {self.expected_poses}')
        self.get_logger().info(f'Tolerancia: {self.tolerance}')

        matched = None
        error = None
        for ex, ey, ez in self.expected_poses:
            error = math.hypot(obj_pose.position.x - ex,
                               obj_pose.position.y - ey)
            if error <= self.tolerance:
                matched = (ex, ey, ez)
                break

        if matched is None:
            self.result_pub.publish(String(data='Pose recibida no coincide con la lista esperada'))
            return

        result ={
            'pose': {
                'x': obj_pose.position.x,
                'y': obj_pose.position.y,
                'z': obj_pose.position.z
            },
            'expected_pose': {
                'x': matched[0],
                'y': matched[1],
                'z': matched[2]
            },
            'error': error
        }

        self.result_pub.publish(String(data=f'{result}'))
        self.precision_pub.publish(Float64(data=error))
        


def main(args=None):
    rclpy.init(args=args)
    node = Comparador()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()
