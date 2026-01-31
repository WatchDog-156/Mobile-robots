import rclpy
from rclpy.node import Node
import math
from geometry_msgs.msg import PoseStamped
from sensor_msgs.msg import LaserScan
from tf_transformations import quaternion_from_euler
from nav_msgs.msg import Odometry


class MoveSimulation(Node):
    def __init__(self, sides, length):
        super().__init__("simulation_publisher")

        if sides <= 2:
            self.get_logger().error("!!!BŁĄD: Liczba boków musi być większa niż 2")
            raise ValueError

        self.sides = sides
        self.length = length
        self.side_nr = 0
        self.side_ended = True
        self.rotation_ended = True
        self.out_of_center = False
        self.angle = math.pi*(sides-2)/sides
        self.radius = length/(2*math.sin(math.pi/self.sides))
        self.obstacle_distance = 0.3
        self.obstacle_detected = False
        self.end_move_position = [0, 0, 0, 0, 0, 0]
        self.position_tolerance = 0.2
        self.orientation_tolerance = 0.2

        self.publisher = self.create_publisher(PoseStamped, "/goal_pose", 10)
        self.scan_sub = self.create_subscription(LaserScan, '/scan', self.scan_callback, 10)
        self.create_subscription(Odometry, "/odom", self.odometry_callback, 10)
        self.timer = self.create_timer(0.1, self.update)
        self.get_logger().info(f"Rozpoczęto proces: {sides}-kąt, bok={length}m, promień={self.radius:.2f}, kąt wewnętrzny={(self.angle*180/math.pi):.2f}°")

    def normalize_angle(self, angle):
        """Normalizuje kąt do zakresu [-pi, pi]"""
        while angle > math.pi:
            angle -= 2*math.pi
        while angle < -math.pi:
            angle += 2*math.pi
        return angle

    def scan_callback(self, msg):
        if msg.ranges:
            min_distance = min(msg.ranges)
            if min_distance < self.obstacle_distance:
                if not self.obstacle_detected:
                    self.get_logger().warn(f"Wykryto przeszkodę w odległości mniejszej niż {self.obstacle_distance}m")
                self.obstacle_detected = True
            else:
                self.obstacle_detected = False

    def odometry_callback(self, msg):
        current_position = msg.pose.pose

        delta_x = abs(current_position.position.x - self.end_move_position[0])
        delta_y = abs(current_position.position.y - self.end_move_position[1])
        delta_position = math.sqrt(delta_x**2 + delta_y**2)

        # Konwersja quaternion na kąt yaw
        x = current_position.orientation.x
        y = current_position.orientation.y
        z = current_position.orientation.z
        w = current_position.orientation.w
        siny_cosp = 2.0 * (w * z + x * y)
        cosy_cosp = 1.0 - 2.0 * (y * y + z * z)
        current_yaw = math.atan2(siny_cosp, cosy_cosp)
        
        # Poprawione obliczanie oczekiwanego kąta
        expected_yaw = self.side_nr * (2*math.pi/self.sides) - self.angle/2
        delta_orientation = abs(self.normalize_angle(current_yaw - expected_yaw))

        self.get_logger().info(
            f"delta_pos={delta_position:.3f}, delta_orient={delta_orientation:.3f}, "
            f"current_yaw={current_yaw:.3f}, expected_yaw={expected_yaw:.3f}", 
            throttle_duration_sec=5.0
        )
        
        # Sprawdzenie osiągnięcia pozycji
        if delta_position < self.position_tolerance:
            if not self.side_ended:
                self.side_ended = True
                self.get_logger().info(f"Wierzchołek {self.side_nr} został osiągnięty")

        # Sprawdzenie osiągnięcia orientacji
        if self.side_ended and delta_orientation < self.orientation_tolerance:
            if not self.rotation_ended:
                self.rotation_ended = True
                self.get_logger().info(f"Rotacja w wierzchołku {self.side_nr} została osiągnięta")

    def update(self):
        self.get_logger().info(
            f"Status: side_ended={self.side_ended}, rotation_ended={self.rotation_ended}, "
            f"out_of_center={self.out_of_center}, side_nr={self.side_nr}", 
            throttle_duration_sec=5.0
        )

        if self.obstacle_detected: 
            return
        
        if self.side_nr >= self.sides:
            self.get_logger().info(f"Figura foremna {self.sides}-kątna została ukończona!")
            self.timer.cancel()
            return

        # Pierwszy ruch - wyjście z centrum do pierwszego wierzchołka
        if not self.out_of_center:
            self.out_of_center = True
            self.side_ended = False
            self.rotation_ended = False

            msg = PoseStamped()
            msg.header.stamp = self.get_clock().now().to_msg()
            msg.header.frame_id = "map"

            msg.pose.position.x = -self.radius
            msg.pose.position.y = 0.0
                
            quaternion = quaternion_from_euler(0, 0, -self.angle/2)
            msg.pose.orientation.x = quaternion[0]
            msg.pose.orientation.y = quaternion[1]
            msg.pose.orientation.z = quaternion[2]
            msg.pose.orientation.w = quaternion[3]

            self.end_move_position = [
                -self.radius, 0, 
                quaternion[0], quaternion[1], quaternion[2], quaternion[3]
            ]
            
            self.publisher.publish(msg)
            self.get_logger().info("Rozpoczęto jazdę do figury")  

        # Rotacja w wierzchołku
        elif self.side_ended and not self.rotation_ended:
            msg = PoseStamped()
            msg.header.stamp = self.get_clock().now().to_msg()
            msg.header.frame_id = "map"

            msg.pose.position.x = self.end_move_position[0]
            msg.pose.position.y = self.end_move_position[1]

            new_angle = self.side_nr * (2*math.pi/self.sides) - self.angle/2
            quaternion = quaternion_from_euler(0, 0, new_angle)
            msg.pose.orientation.x = quaternion[0]
            msg.pose.orientation.y = quaternion[1]
            msg.pose.orientation.z = quaternion[2]
            msg.pose.orientation.w = quaternion[3]

            self.end_move_position[2] = quaternion[0]
            self.end_move_position[3] = quaternion[1]
            self.end_move_position[4] = quaternion[2]
            self.end_move_position[5] = quaternion[3]
            
            self.publisher.publish(msg)
            self.get_logger().info(f"Rozpoczęto rotację w wierzchołku {self.side_nr}")

        # Ruch do kolejnego wierzchołka (poprawiony warunek)
        elif self.rotation_ended and self.side_nr < self.sides:
            self.side_nr += 1
            
            # Sprawdzenie czy to nie był ostatni bok
            if self.side_nr >= self.sides:
                return
                
            self.side_ended = False
            self.rotation_ended = False

            msg = PoseStamped()
            msg.header.stamp = self.get_clock().now().to_msg()
            msg.header.frame_id = "map"

            rotation_angle = 2*math.pi/self.sides
            msg.pose.position.x = (math.cos(rotation_angle) * self.end_move_position[0] - 
                                   math.sin(rotation_angle) * self.end_move_position[1])
            msg.pose.position.y = (math.sin(rotation_angle) * self.end_move_position[0] + 
                                   math.cos(rotation_angle) * self.end_move_position[1])

            msg.pose.orientation.x = self.end_move_position[2]
            msg.pose.orientation.y = self.end_move_position[3]
            msg.pose.orientation.z = self.end_move_position[4]
            msg.pose.orientation.w = self.end_move_position[5]

            self.end_move_position[0] = msg.pose.position.x
            self.end_move_position[1] = msg.pose.position.y

            self.publisher.publish(msg)
            self.get_logger().info(f"Rozpoczęto bok {self.side_nr} wielokąta foremnego")              


def main(args=None):
    rclpy.init(args=args)
    try:
        node = MoveSimulation(4, 1.2)
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    except Exception as e:
        print(f"Błąd: {e}")
    finally:
        if 'node' in locals():
            node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()