"""Detecta retornos aislados del lidar y publica su posicion estimada."""
import json
import math

import rclpy
from geometry_msgs.msg import Pose
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String


def report_qos():
    return QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE,
                      durability=DurabilityPolicy.TRANSIENT_LOCAL)


class Detector(Node):
    def __init__(self):
        super().__init__('detector_objetos')
        self.pose = None
        self.last_report = None
        self.report_pub = self.create_publisher(String, '/objetos_detectados', report_qos())
        self.visual_pub = self.create_publisher(String, '/detecciones_visualizacion', 10)
        self.create_subscription(LaserScan, '/scan', self.scan_callback, 10)
        self.create_subscription(Odometry, '/odom', self.odom_callback, 10)
        self.timer = self.create_timer(1.0, self.publish_detection)

    def odom_callback(self, msg):
        self.pose = msg.pose.pose

    def scan_callback(self, scan):
        valid = [(i, value) for i, value in enumerate(scan.ranges)
                 if math.isfinite(value) and scan.range_min < value < min(scan.range_max, 3.0)]
        if not valid:
            self.last_report = None
            return
        # Un objeto produce un retorno corto rodeado por retornos mas lejanos.
        candidates = []
        for i, distance in valid:
            before = scan.ranges[i - 1] if i else float('inf')
            after = scan.ranges[i + 1] if i + 1 < len(scan.ranges) else float('inf')
            if distance + 0.22 < before and distance + 0.22 < after:
                candidates.append((distance, scan.angle_min + i * scan.angle_increment))
        if candidates:
            distance, angle = min(candidates)
            self.last_report = {'range': round(distance, 3), 'angle': round(angle, 3)}

    def publish_detection(self):
        if self.last_report is None or self.pose is None:
            return
        pose = self.pose
        yaw = 2.0 * math.atan2(pose.orientation.z, pose.orientation.w)
        angle = self.last_report['angle'] + yaw
        report = dict(self.last_report, x=round(pose.position.x + self.last_report['range'] * math.cos(angle), 3),
                      y=round(pose.position.y + self.last_report['range'] * math.sin(angle), 3))
        message = String(data=json.dumps(report, separators=(',', ':')))
        self.report_pub.publish(message)
        self.visual_pub.publish(message)
        self.get_logger().info('Objeto detectado: %s', message.data)


def main(args=None):
    rclpy.init(args=args)
    node = Detector()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()
