#!/usr/bin/env python3

import rclpy
from rclpy.node import Node
import math
from geometry_msgs.msg import TwistStamped
from sensor_msgs.msg import LaserScan

class SquareController(Node):
    def __init__(self):
        super().__init__('square_controller')
        
        self.side_length = 1.5
        self.linear_vel = 0.3
        self.angular_vel = 0.5
        self.obstacle_distance = 0.8
        
        self.current_side = 0
        self.distance = 0.0
        self.angle = 0.0
        self.state = "FORWARD"  # FORWARD, TURNING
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

        if self.state == "FORWARD":
            if self.distance < self.side_length:
                msg.twist.linear.x = self.linear_vel
                self.distance += self.linear_vel * 0.1
            else:
                self.state = "TURNING"
                self.distance = 0.0
                self.angle = 0.0
                
        elif self.state == "TURNING":
            if self.angle < math.pi/2:
                msg.twist.angular.z = self.angular_vel
                self.angle += self.angular_vel * 0.1
            else:
                self.current_side += 1
                if self.current_side < 4:
                    self.state = "FORWARD"
                else:
                    self.get_logger().info("Kwadrat skończony!")
                    self.timer.cancel()
        
        self.publisher.publish(msg)
        self.get_logger().info(f"State: {self.state}, Lin: {msg.twist.linear.x:.2f}, Ang: {msg.twist.angular.z:.2f}")

def main(args=None):
    rclpy.init(args=args)
    node = SquareController()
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