#!/usr/bin/env python3

import rclpy
from rclpy.node import Node
import math
from geometry_msgs.msg import TwistStamped
from sensor_msgs.msg import LaserScan

class CircleController(Node):
    def __init__(self):
        super().__init__('circle_controller')
        
        radius = 1.5
        vel = 0.5
        self.omega = radius/vel
        self.obstacle_distance = 0.8
        self.angle = 0.0
        self.obstacle_detected = False
        
        self.publisher = self.create_publisher(TwistStamped, '/cmd_vel', 10)
        self.scan_sub = self.create_subscription(LaserScan, '/scan', self.scan_callback, 10)
        self.timer = self.create_timer(0.1, self.update)


    def scan_callback(self, msg):
        if msg.ranges:
            min_distance = min(msg.ranges)
            if min_distance < self.obstacle_distance:
                self.obstacle_detected = True
            else:
                self.obstacle_detected = False


    def update(self):
        msg = TwistStamped()

        if self.obstacle_detected: 
            self.publisher.publish(msg)
            return
                
        if self.angle < 2*math.pi:
            msg.twist.linear.x = self.omega
            msg.twist.angular.z = self.omega
            self.angle += self.omega * 0.1
        else:
            self.get_logger().info("Koło skończone!")
            self.timer.cancel()
        
        self.publisher.publish(msg)
        self.get_logger().info(f"Lin: {msg.twist.linear.x:.2f}, Ang: {msg.twist.angular.z:.2f}")

def main(args=None):
    rclpy.init(args=args)
    node = CircleController()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        stop_msg = TwistStamped()
        node.publisher.publish(stop_msg)
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()