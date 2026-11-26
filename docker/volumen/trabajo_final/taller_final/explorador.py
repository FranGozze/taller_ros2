"""Exploracion por fronteras usando el mapa construido por SLAM."""
import json
import math
from collections import deque

import rclpy
from geometry_msgs.msg import PoseStamped
from nav2_msgs.action import NavigateToPose
from nav_msgs.msg import OccupancyGrid, Odometry
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.qos import (
    QoSProfile,
    ReliabilityPolicy,
    DurabilityPolicy,
    qos_profile_sensor_data,
)
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String
from geometry_msgs.msg import Pose, PoseArray, Quaternion


class Explorador(Node):
    def __init__(self):
        super().__init__('guia_exploracion')
        self.pose = None
        self.map_msg = None
        self.detected = 0
        self.goal_handle = None
        self.current_goal = None
        self.goal_started = 0.0
        self.visited_goals = []
        self.exit_found = False
        self.infinite_rays = 0
        self.status_pub = self.create_publisher(String, '/estado_exploracion', 10)
        # self.create_subscription(Pose, '/objetos_detectados', self.report_callback, 10)
        self.create_subscription(Odometry, '/odom', self.odom_callback, 10)
        self.create_subscription(LaserScan, '/scan', self.scan_callback,
                                  qos_profile_sensor_data)
        map_qos = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        self.create_subscription(OccupancyGrid, '/map', self.map_callback, map_qos)
        self.nav_client = ActionClient(self, NavigateToPose, 'navigate_to_pose')
        self.create_timer(1.0, self.control_callback)

    def map_callback(self, msg):
        self.map_msg = msg

    def odom_callback(self, msg):
        self.pose = msg.pose.pose

    def scan_callback(self, scan):
        longest_infinite_run = 0
        current_infinite_run = 0
        for distance in scan.ranges:
            if math.isinf(distance):
                current_infinite_run += 1
                longest_infinite_run = max(
                    longest_infinite_run,
                    current_infinite_run,
                )
            else:
                current_infinite_run = 0

        self.infinite_rays = longest_infinite_run
        if self.infinite_rays >= 160 and not self.exit_found:
            self.exit_found = True
            if self.goal_handle is not None:
                self.goal_handle.cancel_goal_async()
                self.goal_handle = None
                self.current_goal = None
            self.status_pub.publish(String(data=json.dumps({
                'estado': 'salida_encontrada',
                'rayos_infinitos': self.infinite_rays,
            })))
            self.get_logger().info(
                'Salida detectada: %d lecturas infinitas en /scan',
                self.infinite_rays,
            )

    def report_callback(self, msg):
        return  # Deshabilitado temporalmente
        # try:
        #     json.loads(msg.data)
        #     self.detected += 1
        # except json.JSONDecodeError:
        #     self.get_logger().warning('Reporte de objeto invalido ignorado')

    @staticmethod
    def euler_ypr(orientation):
        x = orientation.x
        y = orientation.y
        z = orientation.z
        w = orientation.w

        sinr_cosp = 2.0 * (w * x + y * z)
        cosr_cosp = 1.0 - 2.0 * (x * x + y * y)
        roll = math.atan2(sinr_cosp, cosr_cosp)

        sinp = 2.0 * (w * y - z * x)
        pitch = math.copysign(math.pi / 2.0, sinp) if abs(sinp) >= 1.0 else math.asin(sinp)

        siny_cosp = 2.0 * (w * z + x * y)
        cosy_cosp = 1.0 - 2.0 * (z * z + x * x)
        yaw = math.atan2(siny_cosp, cosy_cosp)
        return roll, pitch, yaw

    def control_callback(self):
        if self.pose is None:
            return
        if self.map_msg is None:
            return
        # Si se detectó la salida, se publica el estado y no se hace nada más.
        if self.exit_found:
            self.status_pub.publish(String(data=json.dumps({
                'estado': 'salida_encontrada',
                'rayos_infinitos': self.infinite_rays,
            })))
            return

        roll, pitch, yaw = self.euler_ypr(self.pose.orientation)
        # Si el robot esta muy inclinado, se detiene y no se mueve hasta que se enderece.
        if abs(roll) > 0.35 or abs(pitch) > 0.35:
            if self.goal_handle is not None:
                self.goal_handle.cancel_goal_async()
                self.goal_handle = None
                self.current_goal = None
            self.status_pub.publish(String(data=json.dumps({
                'estado': 'detenido_por_postura',
                'roll': round(roll, 2),
                'pitch': round(pitch, 2),
            })))
            return

        # Si hay un objetivo en curso, se espera a que termine o se cancele si tarda demasiado.
        now = self.get_clock().now().nanoseconds / 1e9
        if self.goal_handle is not None:
            if now - self.goal_started > 30.0:
                if self.current_goal is not None:
                    self.visited_goals.append(self.current_goal)
                self.goal_handle.cancel_goal_async()
                self.goal_handle = None
                self.current_goal = None
            return


        # Se buscan fronteras. Si no hay ninguna, se publica el estado y se espera a que el mapa cambie.
        frontiers = self.find_frontiers()
        if not frontiers:
            self.status_pub.publish(String(data=json.dumps({
                'estado': 'exploracion_completa',
                'objetos_reportados': self.detected,
            })))
            return

        # Se busca la frontera más cercana que no haya sido visitada y que esté a una distancia mínima del robot.
        robot = (self.pose.position.x, self.pose.position.y)
        candidates = [
            point for point in frontiers
            if not any(math.hypot(point[0] - vx, point[1] - vy) < 0.75
                       for vx, vy in self.visited_goals)
            and math.hypot(point[0] - robot[0], point[1] - robot[1]) > 0.55
        ]
        if not candidates:
            self.status_pub.publish(String(data=json.dumps({
                'estado': 'sin_fronteras_nuevas',
                'objetos_reportados': self.detected,
            })))
            return

        target_x, target_y = min(
            candidates,
            key=lambda point: math.hypot(point[0] - robot[0],
                                         point[1] - robot[1]),
        )
        travel_yaw = math.atan2(
            target_y - self.pose.position.y,
            target_x - self.pose.position.x,
        )
        target = PoseStamped()
        target.header.frame_id = 'map'
        target.header.stamp = self.get_clock().now().to_msg()
        target.pose.position.x = target_x
        target.pose.position.y = target_y
        target.pose.orientation.z = math.sin(travel_yaw / 2.0)
        target.pose.orientation.w = math.cos(travel_yaw / 2.0)

        if not self.nav_client.wait_for_server(timeout_sec=0.1):
            self.status_pub.publish(String(data=json.dumps({'estado': 'nav2_no_disponible'})))
            return

        goal = NavigateToPose.Goal()
        goal.pose = target
        send_future = self.nav_client.send_goal_async(goal)
        send_future.add_done_callback(self.goal_response_callback)
        self.current_goal = (target_x, target_y)
        self.goal_started = now
        self.status_pub.publish(String(data=json.dumps(
            {'objetos_reportados': self.detected,
             'objetivo_mapa': [round(target_x, 2), round(target_y, 2)],
             'estado': 'navegando'})))

    def find_frontiers(self):
        grid = self.map_msg
        width = grid.info.width
        height = grid.info.height
        data = grid.data
        resolution = grid.info.resolution
        origin_x = grid.info.origin.position.x
        origin_y = grid.info.origin.position.y

        # Se generan las celdas de frontera: celdas libres que tienen al menos un vecino desconocido.
        frontier_cells = set()
        for row in range(1, height - 1):
            for col in range(1, width - 1):
                index = row * width + col
                if data[index] != 0:
                    continue
                if any(data[(row + dr) * width + (col + dc)] == -1
                       for dr, dc in ((-1, 0), (1, 0), (0, -1), (0, 1))):
                    frontier_cells.add((row, col))

        # Se agrupan las celdas de frontera en clusters conectados y se calcula la posición promedio de cada cluster.
        clusters = []
        while frontier_cells:
            start = frontier_cells.pop()
            queue = deque([start])
            cluster = []
            while queue:
                row, col = queue.popleft()
                cluster.append((row, col))
                for dr, dc in ((-1, 0), (1, 0), (0, -1), (0, 1)):
                    neighbor = (row + dr, col + dc)
                    if neighbor in frontier_cells:
                        frontier_cells.remove(neighbor)
                        queue.append(neighbor)
            if len(cluster) >= 3:
                clusters.append(cluster)

        # Se calcula la posición promedio de cada cluster y se devuelve como una lista de coordenadas (x, y) en el marco de referencia del mapa.
        frontiers = []
        for cluster in clusters:
            row = sum(cell[0] for cell in cluster) / len(cluster)
            col = sum(cell[1] for cell in cluster) / len(cluster)
            x = origin_x + (col + 0.5) * resolution
            y = origin_y + (row + 0.5) * resolution
            frontiers.append((x, y))
        return frontiers

    def goal_response_callback(self, future):
        goal_handle = future.result()
        if not goal_handle.accepted:
            self.goal_handle = None
            if self.current_goal is not None:
                self.visited_goals.append(self.current_goal)
                self.current_goal = None
            return
        self.goal_handle = goal_handle
        goal_handle.get_result_async().add_done_callback(self.goal_result_callback)

    def goal_result_callback(self, _future):
        if self.current_goal is not None:
            self.visited_goals.append(self.current_goal)
            self.current_goal = None
        self.goal_handle = None


def main(args=None):
    rclpy.init(args=args)
    node = Explorador()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()
