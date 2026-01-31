import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist, PolygonStamped, Point32
from sensor_msgs.msg import LaserScan
import math


BLUE = '\033[94m'
GREEN = '\033[92m'
RED = '\033[91m'
YELLOW = '\033[93m'
RESET = '\033[0m'


class Zone:
    def __init__(self, name, length, width, action, ratio, topic, freq):
        self.name=name
        self.length=length
        self.width=width
        self.action=action
        self.slowdown_ratio=ratio
        self.topic_name=topic
        self.frequency=freq
        self.publisher=None
        self.timer=None


class CollisionMonitor(Node):
    def __init__(self):
        super().__init__('collision_monitor')

        self.zone_names=["PolygonStop", "PolygonSlow", "PolygonVerySlow", "PolygonStopBack", "PolygonSlowBack"]
        self.zones=[]
        self.load_zones()

        self.current_speed_ratio=1.0
        
        self.scan_sub = self.create_subscription(LaserScan, '/scan', self.scan_callback, 10)
        self.cmd_sub = self.create_subscription(Twist, '/cmd_vel_teleop', self.cmd_vel_callback, 10)

        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel', 10)
    
        self.get_logger().info(f"{GREEN}Utworzono monitor kolizji :){RESET}")
    
    def load_zones(self):
        for name in self.zone_names:
            self.declare_parameter(f'{name}.polygon_width', 1.0)
            self.declare_parameter(f'{name}.polygon_length', 1.0)
            self.declare_parameter(f'{name}.action_type', 'slowdown')
            self.declare_parameter(f'{name}.slowdown_ratio', 1.0)
            self.declare_parameter(f'{name}.polygon_topic', f'{name}')
            self.declare_parameter(f'{name}.frequency', 10.0)

            width=self.get_parameter(f'{name}.polygon_width').value
            lenght=self.get_parameter(f'{name}.polygon_length').value
            action=self.get_parameter(f'{name}.action_type').value
            ratio=self.get_parameter(f'{name}.slowdown_ratio').value
            topic=self.get_parameter(f'{name}.polygon_topic').value
            freq=self.get_parameter(f'{name}.frequency').value
            
            new_zone=Zone(name, lenght, width, action, ratio, topic, freq)
            new_zone.publisher=self.create_publisher(PolygonStamped, topic, 10)
            new_zone.timer=self.create_timer(1.0/freq, lambda zone=new_zone: self.publish_zone_rviz(zone))
            self.zones.append(new_zone)
            self.get_logger().info(f"{BLUE}Skonfigurowano strefę {name} typu {action}{RESET}")

    def publish_zone_rviz(self, zone):
        msg=PolygonStamped()
        msg.header.stamp=self.get_clock().now().to_msg()
        msg.header.frame_id='lidar'
        # msg.header.frame_id='lidar_link'

        p1=Point32(x=0.0, y=zone.width/2.0, z=0.0)
        p2=Point32(x=float(zone.length), y=zone.width/2.0, z=0.0)
        p3=Point32(x=float(zone.length), y=-zone.width/2.0, z=0.0)
        p4=Point32(x=0.0, y=-zone.width/2.0, z=0.0)
        msg.polygon.points=[p1, p2, p3, p4]
        
        zone.publisher.publish(msg)

    def scan_callback(self, msg):
        slow_detected=False
        stop_detected=False
        slowdown_ratio=1.0

        angle=msg.angle_min
        for r in msg.ranges:
            if math.isinf(r) or math.isnan(r):
                angle+=msg.angle_increment
                continue

            x=r*math.cos(angle) 
            y=r*math.sin(angle)

            for zone in self.zones:
                if self.in_zone(x, y, zone):
                    if zone.action=='slowdown':
                        slow_detected=True
                        if slowdown_ratio>zone.slowdown_ratio:
                            slowdown_ratio=zone.slowdown_ratio
                    elif zone.action=='stop':
                        stop_detected=True

            angle+=msg.angle_increment

        if stop_detected:
            self.current_speed_ratio=0.0
            self.cmd_pub.publish(Twist())
            self.get_logger().info(f"{RED}Wykryto obiekt w strefie: stop{RESET}", throttle_duration_sec=5.0)
        elif slow_detected:
            self.current_speed_ratio=slowdown_ratio
            self.get_logger().info(f"{YELLOW}Wykryto obiekt w strefie: slowdown{RESET}", throttle_duration_sec=5.0)
        else:
            self.current_speed_ratio=1.0

        self.get_logger().info(f"Aktualne speed ratio wynosi: {self.current_speed_ratio}", throttle_duration_sec=5.0)

    def in_zone(self, x, y, zone):
        if zone.length>0:
            x_in=(0.0<=x<=zone.length)
        else:
            x_in=(zone.length<=x<=0.0)

        half_width=zone.width/2.0
        y_in=(-half_width<=y<=half_width)

        return x_in and y_in

    def cmd_vel_callback(self, msg):
        new_cmd=Twist()
        new_cmd.linear.x=msg.linear.x*self.current_speed_ratio
        new_cmd.linear.y=msg.linear.y*self.current_speed_ratio
        new_cmd.angular.z=msg.angular.z*self.current_speed_ratio
        self.cmd_pub.publish(new_cmd)


def main(args=None):
    rclpy.init(args=args)
    node = CollisionMonitor()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    except Exception as e:
        if node:
            node.get_logger().error(f"Wystąpił błąd: {e}")
    finally:
        if node:
            stop_msg = Twist()
            node.cmd_pub.publish(stop_msg)
            node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()