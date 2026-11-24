"""Compara la posicion reportada de un objeto con la pose actual del robot."""
import json
import math

import rclpy
from nav_msgs.msg import Odometry
from rclpy.node import Node
from std_msgs.msg import String
from geometry_msgs.msg import Pose, PoseArray, Quaternion


class Comparador(Node):
    def __init__(self):
        super().__init__('comparador_objetos')
        self.pose = None
        self.result_pub = self.create_publisher(String, '/comparacion_objetos', 10)
        self.summary_pub = self.create_publisher(String, '/precision_detecciones', 10)
        self.create_subscription(Pose, '/objetos_detectados', self.report_callback, 10)
        self.create_subscription(Odometry, '/odom', self.odom_callback, 10)

    def odom_callback(self, msg):
        self.pose = msg.pose.pose

    def report_callback(self, msg):
        return  # Deshabilitado temporalmente
        # if self.pose is None:
        #     return
        # try:
        #     report = json.loads(msg.data)
        #     error = math.hypot(report['x'] - self.pose.position.x,
        #                        report['y'] - self.pose.position.y)
        # except (json.JSONDecodeError, KeyError, TypeError):
        #     self.get_logger().warning('Reporte mal formado: %r', msg.data)
        #     return
        # result = dict(report, distancia_robot=round(error, 3))
        # output = String(data=json.dumps(result, separators=(',', ':')))
        # self.result_pub.publish(output)
        # self.summary_pub.publish(String(data=json.dumps(
        #     {'ultima_distancia_robot': round(error, 3)})))


def main(args=None):
    rclpy.init(args=args)
    node = Comparador()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()
