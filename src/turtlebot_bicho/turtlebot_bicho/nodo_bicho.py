import math
import random

import rclpy
from geometry_msgs.msg import Twist
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan


class NodoBicho(Node):
    def __init__(self):
        super().__init__("nodo_bicho")
        self.publicador_vel = self.create_publisher(Twist, "/cmd_vel", 10)
        self.suscriptor_lidar = self.create_subscription(
            LaserScan, "/scan", self.procesar_lidar_callback, qos_profile_sensor_data
        )
        self.cmd = Twist()
        self.girando = False
        self.velocidad_giro = 0.0
        self.get_logger().info("Nodo Bicho iniciado y escuchando al lidar.")

    def procesar_lidar_callback(self, msg):
        distancia_frontal = self._distancia_frontal(msg)
        if distancia_frontal < 0.5:
            if not self.girando:
                self.girando = True
                self.velocidad_giro = random.choice([-0.25, 0.25])
                self.get_logger().info("Obstáculo cercano; girando.")
            self.cmd.linear.x = 0.0
            self.cmd.angular.z = self.velocidad_giro
        else:
            if self.girando:
                self.get_logger().info("Camino libre; avanzando.")
                self.girando = False
            self.cmd.linear.x = 0.15
            self.cmd.angular.z = 0.0
        self.publicador_vel.publish(self.cmd)

    @staticmethod
    def _distancia_frontal(scan):
        readings_in_front = []
        valid_distances = []
        for index, distance in enumerate(scan.ranges):
            angle = scan.angle_min + index * scan.angle_increment
            angle = math.atan2(math.sin(angle), math.cos(angle))
            if abs(angle) > math.pi / 2:
                continue
            readings_in_front.append(distance)
            if math.isfinite(distance) and scan.range_min <= distance <= scan.range_max:
                valid_distances.append(distance)
            elif math.isinf(distance) and distance > 0:
                valid_distances.append(scan.range_max)

        if not readings_in_front or not valid_distances:
            return 0.0
        return min(valid_distances)


def main(args=None):
    rclpy.init(args=args)
    nodo = NodoBicho()
    try:
        rclpy.spin(nodo)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        nodo.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
