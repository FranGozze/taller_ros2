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
from geometry_msgs.msg import Pose, PoseArray, Quaternion
from visualization_msgs.msg import Marker, MarkerArray
import numpy as np
from rclpy.duration import Duration
from rclpy.time import Time
from tf2_ros import Buffer, TransformListener

import random

def report_qos():
    return QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE,
                      durability=DurabilityPolicy.TRANSIENT_LOCAL)

def yaw_de_quaternion(q: Quaternion) -> float:    
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))

class Detector(Node):
    def __init__(self):
        super().__init__('detector_objetos')
        self.pose = None
        self.last_report = None
        self.declare_parameter('map_frame', 'map')
        self.map_frame = self.get_parameter('map_frame').value
        self.declare_parameter('radio_grupo', 0.30) # radio maximo para agrupar detecciones
        self.declare_parameter('max_puntos', 150) # cantidad maxima de puntos que se guardan para un objeto candidato
        self.max_puntos = self.get_parameter('max_puntos').value
        self.declare_parameter('min_distance', 0.1) # distancia minima para considerar un retorno como valido
        self.declare_parameter('max_distance', 1.0) # distancia maxima para considerar un retorno como valido
        self.radio = self.get_parameter('radio_grupo').value
        self.min_distance = self.get_parameter('min_distance').value
        self.max_distance = self.get_parameter('max_distance').value



        self.report_pub = self.create_publisher(Pose, '/objetos_detectados', report_qos())        
        self.visual_marker_pub = self.create_publisher(MarkerArray, '/detecciones_markers', 10)
        self.create_subscription(LaserScan, '/scan', self.scan_callback, 10)
        self.create_subscription(Odometry, '/odom', self.odom_callback, 10)
        self.timer = self.create_timer(10.0, self.publish_detection)
        # self.timer_juntar = self.create_timer(5.0, self.juntar_candidatos)
        self.reportadas = [] # posiciones de objetos ya reportados
        self.candidates = [] # posiciones de objetos candidatos a reportar
        self.markers = MarkerArray()

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self, spin_thread=True)
        self.aviso_tf_mostrado = False

    def obtener_transform_a_map(self, frame_id_scan, instante):
            """
            Busca la transformada del lidar a `map` en el instante del scan.
    
            Busca en tf2 la transformada del frame del lidar a `map` en el
            instante del scan (no la última: girando, 0.1 s de desfase corren el
            punto varios centímetros). None si no está disponible.
            """
            try:
                return self.tf_buffer.lookup_transform(
                    self.map_frame, frame_id_scan, Time.from_msg(instante),
                    timeout=Duration(seconds=0.1))
            except Exception as e:
                if not self.aviso_tf_mostrado:
                    self.get_logger().warn(
                        f'Todavía no hay tf {frame_id_scan}->{self.map_frame}: {e}')
                    self.aviso_tf_mostrado = True
                return None

    def odom_callback(self, msg):
        self.pose = msg.pose.pose
  
    def scan_callback(self, scan):
        # Refactorizar luego: hacer todos los calculos en un for.
        transform = self.obtener_transform_a_map(scan.header.frame_id, scan.header.stamp)
        if transform is None:
            return
        tx = transform.transform.translation.x
        ty = transform.transform.translation.y

        rangos = np.array(scan.ranges, dtype=np.float64)
        n = len(rangos)
        angulos = scan.angle_min + np.arange(n) * scan.angle_increment

        valid = np.isfinite(rangos) & (rangos > self.min_distance) & (rangos < self.max_distance)
        
        # intensidades = np.array(scan.intensities, dtype=np.float64)
        # if any(intensidades >= 0.5):
        #     self.get_logger().info('Intensidades detectadas en /scan, filtrando por intensidad >= 0.5')
        # valid &= np.isfinite(intensidades) & (intensidades >= 0.5)

        xs_laser = rangos * np.cos(angulos)
        ys_laser = rangos * np.sin(angulos)

        yaw = yaw_de_quaternion(transform.transform.rotation)
        c, s = math.cos(yaw), math.sin(yaw)

        xs_map = tx + c * xs_laser - s * ys_laser
        ys_map = ty + s * xs_laser + c * ys_laser

        points = list(zip(xs_map[valid], ys_map[valid]))
        
        for x, y in points:
            self.agregar(x, y)        
        
    def juntar_candidatos(self):
            """Junta candidatos a objeto detectado que estén cerca."""        
            nuevos = []
            original_count = len(self.candidates)
            for g in self.candidates:
                median = np.median(np.array(g['puntos']), axis=0)
                for h in nuevos:
                    median_h = np.median(np.array(h['puntos']), axis=0)
                    center_distance = math.hypot(median[0] - median_h[0], median[1] - median_h[1])
                    any_distance = any(math.hypot(px - median_h[0], py - median_h[1]) < self.radio for px, py in g['puntos'])
                    if center_distance < self.radio or any_distance:
                        h['puntos'].extend(g['puntos'])
                        h['cycles'] = max(h['cycles'], g['cycles'])
                        h['publicado'] = h['publicado'] or g['publicado']
                        break
                else:
                    nuevos.append(g)
            for g in nuevos:
                g['puntos'] = random.sample(g['puntos'], min(len(g['puntos']), self.max_puntos))
            self.candidates = nuevos
            self.get_logger().info(f'Juntando candidatos: {original_count} -> {len(self.candidates)}')
            # self.publish_detection()

    def agregar(self, x, y):
        """Suma (x, y) al grupo cuya mediana está a menos de `radio_grupo`.

        Si no entra en ninguno, arma un grupo nuevo. Mediana y no promedio:
        unos pocos puntos que caen lejos de la caja no la mueven.
        """
        for g in self.candidates:
            median = np.median(np.array(g['puntos']), axis=0)
            center_distance = math.hypot(x - median[0], y - median[1])
            any_distance = any(math.hypot(x -px, y - py) < self.radio for px, py in g['puntos'])
            if center_distance < self.radio or any_distance:
                g['puntos'].append((x, y))                
                # self.publish_detection()
                return
        self.candidates.append({'puntos': [(x, y)], 'publicado': False, "cycles": 0})        
        # self.quizas_publicar(self.candidates[-1])

    def publish_detection(self):
        self.juntar_candidatos()        
        self.get_logger().info(f'Publicando {len(self.candidates)} candidatos a objeto detectado.')
        for g in self.candidates:
            g['cycles'] += 1
            if g['cycles'] > 10:  # Si no se publica en 10 ciclos, se descarta
                self.candidates.remove(g)
                continue
            if g['cycles'] < 2:  # Esperar al menos 1 ciclo antes de publicar
                continue

            median = np.median(np.array(g['puntos']), axis=0)
            if len(g['puntos']) < 10 or g['publicado'] or any(math.hypot(median[0] - r[0], median[1] - r[1]) < self.radio for r in self.reportadas):
                continue
            min_point = min(g['puntos'], key=lambda p: (p[0], p[1]))
            max_point = max(g['puntos'], key=lambda p: (p[0], p[1]))
            if math.hypot(median[0] - min_point[0], median[1] - min_point[1]) < self.radio and math.hypot(max_point[0] - median[0], max_point[1] - median[1]) < self.radio and math.hypot(max_point[0] - min_point[0], max_point[1] - min_point[1]) > self.radio:
            # if math.hypot(max_point[0] - min_point[0], max_point[1] - min_point[1]) < self.radio:                
                g['publicado'] = True
                self.reportadas.append(median)
                candidate = Pose()
                candidate.position.x = round(median[0], 3)
                candidate.position.y = round(median[1], 3)
                candidate.position.z = 0.0
                candidate.orientation = Quaternion(w=1.0, x=0.0, y=0.0, z=0.0)
                self.report_pub.publish(candidate)

                marker = Marker()
                marker.header.frame_id = self.map_frame
                marker.header.stamp = self.get_clock().now().to_msg()
                marker.ns = "detecciones"
                marker.id = random.randint(0, 1000000)
                marker.type = Marker.SPHERE
                marker.action = Marker.ADD
                marker.pose.position.x = candidate.position.x
                marker.pose.position.y = candidate.position.y
                marker.pose.position.z = 0.0
                marker.pose.orientation = Quaternion(w=1.0, x=0.0, y=0.0, z=0.0)
                marker.scale.x = 0.2
                marker.scale.y = 0.2
                marker.scale.z = 0.2
                marker.color.a = 1.0
                marker.color.r = 1.0
                marker.color.g = 0.0
                marker.color.b = 0.0
                
                self.markers.markers.append(marker)
                # continue
        self.visual_marker_pub.publish(self.markers)
        # if self.last_report is None or self.pose is None:
        #     return
        # objetos = PoseArray()
        # for candidate in self.candidates:
        #     objetos.poses.append(candidate)
        # self.report_pub.publish(objetos)
        
        # self.reportadas.append(self.last_report)
        


def main(args=None):
    rclpy.init(args=args)
    node = Detector()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()
