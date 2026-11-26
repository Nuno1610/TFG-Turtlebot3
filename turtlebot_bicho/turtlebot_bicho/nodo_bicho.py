import rclpy #Librería principal de ROS2 para Python
from rclpy.node import Node #Casi cualquier cosa en ROS2 es un nodo, así que importamos la clase Node
from geometry_msgs.msg import Twist #Tipo de mensaje estandar para enviar velocidades lineales y angulares
from sensor_msgs.msg import LaserScan #Tipo de mensaje estandar para recibir datos del Lidar
import math #Modulo estandar de matemáticas, lo usaremos para comprobar si la distancia es infinita
import random #Usado para elegir aleatoriamente entre girar a la izquierda o a la derecha

class NodoBicho(Node): 
    def __init__(self):
        super().__init__('nodo_bicho') # Damos nombre al nodo
        
        # 1. PUBLICADOR: Para enviar comandos de movimiento
        self.publicador_vel = self.create_publisher(Twist, '/cmd_vel', 10)
        
        # 2. SUSCRIPTOR: Para "escuchar" al Lidar
        self.suscriptor_lidar = self.create_subscription(
            LaserScan, 
            '/scan', 
            self.procesar_lidar_callback, 
            10)
        
        # Variables de estado
        self.cmd = Twist()
        self.girando = False
        self.velocidad_giro = 0.0
        
        self.get_logger().info("¡Nodo Bicho iniciado y escuchando al Lidar!")

    def procesar_lidar_callback(self, msg):
        # Esta función se ejecuta automáticamente cada vez que llega un mensaje del Lidar.
        
        # El TurtleBot3 tiene 360 grados. El índice 0 es justo el frente.
        #Lado izquierdo es 90, lado derecho es 270.
        rayos_izq = msg.ranges[0:91]

        rayos_der = msg.ranges[270:360]

        cono_frontal = rayos_izq + rayos_der
        
        # Gazebo a veces devuelve 'inf' (infinito) si no hay pared en el rango máximo del Lidar.
        # Si es infinito, asumimos que está libre y le damos un valor seguro (ej. 3.5 metros).
        rayos_validos = [distancia for distancia in cono_frontal if not math.isinf(distancia) and not math.isnan(distancia)]
        
        if len(rayos_validos) > 0:
            distancia_frontal = min(rayos_validos)
        else:
            distancia_frontal = 3.5

        # LÓGICA DEL "BICHO"
        if distancia_frontal < 0.2:
            # OBSTÁCULO A MENOS DE 20 CM
            if not self.girando:
                self.girando = True
                # Elegimos aleatoriamente izquierda o derecha como pedía el ejercicio
                self.velocidad_giro = random.choice([-0.25, 0.25])
                self.get_logger().info('¡Obstáculo! Girando...')
            
            # Detenemos el avance lineal y aplicamos el giro
            self.cmd.linear.x = 0.0
            self.cmd.angular.z = self.velocidad_giro
        else:
            # CAMINO DESPEJADO
            if self.girando:
                self.get_logger().info('Camino libre. Avanzando...')
                self.girando = False
            
            # Avanzamos en línea recta sin girar
            self.cmd.linear.x = 0.15 # metros por segundo
            self.cmd.angular.z = 0.0 # sin rotación

        # Finalmente, publicamos el mensaje en /cmd_vel
        self.publicador_vel.publish(self.cmd)

def main(args=None):
    rclpy.init(args=args)
    nodo = NodoBicho()
    rclpy.spin(nodo) # Mantiene el nodo vivo y escuchando
    nodo.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()