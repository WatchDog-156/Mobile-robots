import rclpy
from rclpy.node import Node
from nav2_simple_commander.robot_navigator import BasicNavigator
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Odometry
import math
from sensor_msgs.msg import LaserScan
from tf_transformations import quaternion_from_euler
import time

class Wielokaty(Node):
    def __init__(self, sides, length):
        super().__init__('Goal_publisher')
        
        self.sides = sides
        self.side_length = length
        self.current_side = 0
        
        self.is_finished = False
        self.at_start_point = False
        self.goal_sent = False

        self.current_x = 0.0
        self.current_y = 0.0
        self.current_yaw = 0.0
        
        self.obstacle_dist = 0.5
        self.obstacle_detected = False
        
        self.pos_tolerance = 0.4  
        self.rot_tolerance = 0.2 
        
        self.GOAL_TIMEOUT = 120.0
        self.goal_start_time = None
        
        self.goal_retry_count = 0
        self.MAX_GOAL_RETRIES = 5 
        
        self.min_distance_to_goal = float('inf')
        self.distance_increasing_counter = 0
        self.DISTANCE_INCREASING_THRESHOLD = 10

        self.stable_counter = 0
        self.STABLE_CHECKS_REQUIRED = 3

        self.debug_counter = 0
        
        self.goals = self.calculate_goals()
        
        self.odom_sub = self.create_subscription(Odometry, '/odom', self.odom_callback, 10)
        self.scan_sub = self.create_subscription(LaserScan, '/scan', self.scan_callback, 10)

        self.navigator = BasicNavigator()
        self.navigator.waitUntilNav2Active()
        self.timer = self.create_timer(0.2, self.update)

        self.get_logger().info(f"Rozpoczęto proces: {sides}-kąt, bok={length}m, celów: {len(self.goals)}")
    
    def calculate_goals(self):
        goals = []
        R = self.side_length/(2*math.sin(math.pi/self.sides))
        external_angle = (math.pi - (math.pi*(self.sides-2)/self.sides))/2.0
        
        for i in range(self.sides+1):
            angle = i * (2 * math.pi / self.sides)
            x = R * math.cos(angle)
            y = R * math.sin(angle)
            
            # Cel 1: Pozycja (ruch do wierzchołka)
            msg_pos = PoseStamped()
            msg_pos.header.frame_id = 'map'
            msg_pos.pose.position.x = x
            msg_pos.pose.position.y = y
            msg_pos.pose.position.z = 0.0

            if i == 0:
                # Pierwszy punkt - orientacja domyślna
                msg_pos.pose.orientation.x = 0.0
                msg_pos.pose.orientation.y = 0.0
                msg_pos.pose.orientation.z = 0.0
                msg_pos.pose.orientation.w = 1.0
            else:
                # Kopiuj orientację z poprzedniego celu rotacji
                prev_rotation = goals[-1]  # Ostatni dodany cel (rotacja)
                msg_pos.pose.orientation.x = prev_rotation.pose.orientation.x
                msg_pos.pose.orientation.y = prev_rotation.pose.orientation.y
                msg_pos.pose.orientation.z = prev_rotation.pose.orientation.z
                msg_pos.pose.orientation.w = prev_rotation.pose.orientation.w
            
            goals.append(msg_pos)
            
            # Cel 2: Rotacja (obrót w miejscu)
            msg_rot = PoseStamped()
            msg_rot.header.frame_id = 'map'
            msg_rot.pose.position.x = x
            msg_rot.pose.position.y = y
            msg_rot.pose.position.z = 0.0

            if i == 0:
                rotation_angle = math.pi/2.0 + external_angle
            else:
                rotation_angle = math.pi/2.0 + (i+1) * external_angle
            
            quaternion = quaternion_from_euler(0, 0, rotation_angle)
            msg_rot.pose.orientation.x = quaternion[0]
            msg_rot.pose.orientation.y = quaternion[1]
            msg_rot.pose.orientation.z = quaternion[2]
            msg_rot.pose.orientation.w = quaternion[3]
            
            goals.append(msg_rot)

            self.get_logger().info(
                f"Wierzchołek {i+1}: x={x:.2f}, y={y:.2f}, rot={rotation_angle*180/math.pi:.2f}°"
            )
        
        return goals

    def odom_callback(self, msg):
        current_position = msg.pose.pose

        self.current_x = current_position.position.x
        self.current_y = current_position.position.y

        x = current_position.orientation.x
        y = current_position.orientation.y
        z = current_position.orientation.z
        w = current_position.orientation.w
        siny_cosp = 2.0 * (w * z + x * y)
        cosy_cosp = 1.0 - 2.0 * (y * y + z * z)
        self.current_yaw = math.atan2(siny_cosp, cosy_cosp)

    def scan_callback(self, msg):
        if msg.ranges:
            min_distance = min(msg.ranges)
            if min_distance < self.obstacle_dist:
                if not self.obstacle_detected:
                    self.get_logger().warn(f"Wykryto przeszkodę w odległości mniejszej niż {self.obstacle_dist}m")
                    self.navigator.cancelTask()
                self.obstacle_detected = True
            else:
                if self.obstacle_detected:
                    if self.current_side <= self.sides*2 and not self.goal_sent:
                        self.send_next_goal()
                self.obstacle_detected = False        
    
    def check_position_reached(self):
        """Sprawdza czy robot osiągnął pozycję docelową"""
        if self.current_side > self.sides*2:
            return False
        
        # Używamy bezpośrednio current_side jako indeksu (cele są sekwencyjne)
        target = self.goals[self.current_side]
        distance = math.sqrt(
            (target.pose.position.x - self.current_x)**2 + 
            (target.pose.position.y - self.current_y)**2
        )
        return distance < self.pos_tolerance
    
    def check_rotation_reached(self):
        """Sprawdza czy robot osiągnął rotację docelową"""
        if self.current_side > self.sides*2:
            return False
        
        # Używamy bezpośrednio current_side jako indeksu (cele są sekwencyjne)
        target = self.goals[self.current_side]
        x = target.pose.orientation.x
        y = target.pose.orientation.y
        z = target.pose.orientation.z
        w = target.pose.orientation.w
        siny_cosp = 2.0 * (w * z + x * y)
        cosy_cosp = 1.0 - 2.0 * (y * y + z * z)
        target_yaw = math.atan2(siny_cosp, cosy_cosp)
        
        # Różnica kątów z uwzględnieniem wraparound (-π do π)
        diff = abs(target_yaw - self.current_yaw)
        if diff > math.pi:
            diff = 2 * math.pi - diff
        
        return diff < self.rot_tolerance
    
    def send_next_goal(self):
        if self.current_side > self.sides*2:
            return
        
        next_goal = self.goals[self.current_side]
        next_goal.header.stamp = self.navigator.get_clock().now().to_msg()
        
        self.navigator.goToPose(next_goal)
        self.goal_sent = True
        self.stable_counter = 0
        
        if self.goal_retry_count == 0:
            self.goal_start_time = time.time()
            self.min_distance_to_goal = float('inf')
            self.distance_increasing_counter = 0
        
        x = next_goal.pose.orientation.x
        y = next_goal.pose.orientation.y
        z = next_goal.pose.orientation.z
        w = next_goal.pose.orientation.w
        siny_cosp = 2.0 * (w * z + x * y)
        cosy_cosp = 1.0 - 2.0 * (y * y + z * z)
        next_yaw = math.atan2(siny_cosp, cosy_cosp)

        goal_type = "pozycja" if self.current_side % 2 == 0 else "rotacja"
        
        if self.current_side == 0:
            self.get_logger().info(
                f"[{goal_type}] Ruch do punktu startowego (1/{self.sides*2 + 1}) -> "
                f"({next_goal.pose.position.x:.2f}, {next_goal.pose.position.y:.2f}, {next_yaw*180/math.pi:.2f}°) "
                f"[próba {self.goal_retry_count + 1}]"
            )
        elif self.current_side == self.sides*2:
            self.get_logger().info(
                f"[{goal_type}] Ruch do punktu startowego ({self.sides*2 + 1}/{self.sides*2 + 1}) -> "
                f"({next_goal.pose.position.x:.2f}, {next_goal.pose.position.y:.2f}, {next_yaw*180/math.pi:.2f}°) "
                f"[próba {self.goal_retry_count + 1}]"
            )
        else:
            self.get_logger().info(
                f"[{goal_type}] Ruch do punktu {self.current_side + 1}/{self.sides*2 + 1} -> "
                f"({next_goal.pose.position.x:.2f}, {next_goal.pose.position.y:.2f}, {next_yaw*180/math.pi:.2f}°) "
                f"[próba {self.goal_retry_count + 1}]"
            )
    
    def move_to_next_goal(self, reason=""):
        if reason:
            self.get_logger().info(f"➜ {reason}")
        
        if self.current_side == 0:
            self.get_logger().info("✓ Osiągnięto punkt startowy, rozpoczynam rysowanie figury.")
            self.at_start_point = True
        elif self.current_side == self.sides*2:
            self.get_logger().info("🎉 Rysowanie figury zakończone!")
        else:
            self.get_logger().info(f"✓ Osiągnięto punkt {self.current_side + 1}/{self.sides*2 + 1}")
        
        self.current_side += 1
        self.goal_sent = False
        self.stable_counter = 0
        self.goal_retry_count = 0
                
    def update(self):
        self.debug_counter += 1
        
        if self.is_finished:
            return
        
        if self.obstacle_detected:
            return
        
        if self.current_side > self.sides*2:
            if not self.is_finished:
                self.get_logger().info(f"🏁 Rysowanie figury zakończone!")
                self.is_finished = True
            return
        
        if not self.goal_sent:
            self.send_next_goal()
            return
        
        # Sprawdzenie timeoutu
        if self.goal_start_time is not None:
            elapsed_time = time.time() - self.goal_start_time
            if elapsed_time > self.GOAL_TIMEOUT:
                self.get_logger().warn(
                    f"⏱️ TIMEOUT! Minęło {elapsed_time:.1f}s"
                )
                self.navigator.cancelTask()
                self.move_to_next_goal(f"Przekroczono timeout ({self.GOAL_TIMEOUT}s), przechodzę do następnego punktu")
                return
        
        if self.navigator.isTaskComplete():
            result = self.navigator.getResult()
            
            if self.current_side % 2 == 0:  # Cel pozycyjny
                if self.check_position_reached():
                    self.get_logger().info(f"✓ Nav2 zakończył - pozycja OK!")
                    self.move_to_next_goal()
                else:
                    self.goal_retry_count += 1
                    if self.goal_retry_count > self.MAX_GOAL_RETRIES:
                        self.move_to_next_goal(f"Zaakceptowano po {self.MAX_GOAL_RETRIES} próbach")
                    else:
                        self.get_logger().warn(f"⚠ Pozycja nieosiągnięta, ponawiam ({self.goal_retry_count}/{self.MAX_GOAL_RETRIES})")
                        self.goal_sent = False
            else:  # Cel rotacyjny
                if self.check_rotation_reached():
                    self.get_logger().info(f"✓ Nav2 zakończył - rotacja OK!")
                    self.move_to_next_goal()
                else:
                    self.goal_retry_count += 1
                    if self.goal_retry_count > self.MAX_GOAL_RETRIES:
                        self.move_to_next_goal(f"Zaakceptowano po {self.MAX_GOAL_RETRIES} próbach")
                    else:
                        self.get_logger().warn(f"⚠ Rotacja nieosiągnięta, ponawiam ({self.goal_retry_count}/{self.MAX_GOAL_RETRIES})")
                        self.goal_sent = False
            return
        
        # Sprawdzenie stabilnego osiągnięcia celu (wcześniejsze zakończenie)
        if self.current_side % 2 == 0:  # Cel pozycyjny
            if self.check_position_reached():
                self.stable_counter += 1
                if self.stable_counter >= self.STABLE_CHECKS_REQUIRED:
                    self.get_logger().info("✓ Pozycja osiągnięta stabilnie - przerywam nawigację!")
                    self.navigator.cancelTask()
                    self.move_to_next_goal()
            else:
                if self.stable_counter > 0:
                    self.stable_counter = 0
        else:  # Cel rotacyjny
            if self.check_rotation_reached():
                self.stable_counter += 1
                if self.stable_counter >= self.STABLE_CHECKS_REQUIRED:
                    self.get_logger().info("✓ Rotacja osiągnięta stabilnie - przerywam nawigację!")
                    self.navigator.cancelTask()
                    self.move_to_next_goal()
            else:
                if self.stable_counter > 0:
                    self.stable_counter = 0


def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = Wielokaty(5, 1.2)
        rclpy.spin(node)
    except KeyboardInterrupt:
        print("\n🛑 Przerwano przez użytkownika")
    except Exception as e:
        if node:
            node.get_logger().error(f"❌ Wystąpił błąd: {e}")
        else:
            print(f"❌ Błąd przed inicjalizacją node: {e}")
    finally:
        if node:
            try:
                node.navigator.lifecycleShutdown()
                node.destroy_node()
            except:
                pass
        rclpy.shutdown()

if __name__=='__main__':
    main()