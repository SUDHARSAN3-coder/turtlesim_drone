#!/usr/bin/env python3

import math
import rclpy
from rclpy.node import Node

from geometry_msgs.msg import Twist
from turtlesim.msg import Pose
from turtlesim.srv import SetPen


class DrawDroneNode(Node):
   
    def __init__(self):
        super().__init__('draw_drone_node')

        self.cmd_vel_pub = self.create_publisher(Twist, '/turtle1/cmd_vel', 10)

        self.pose_sub = self.create_subscription(
            Pose, '/turtle1/pose', self.pose_callback, 10
        )

        self.pen_client = self.create_client(SetPen, '/turtle1/set_pen')

        self.pose = None

        self.get_logger().info('Waiting for first pose message from turtlesim...')
        while rclpy.ok() and self.pose is None:
            rclpy.spin_once(self, timeout_sec=0.1)
        self.get_logger().info('Pose received. Starting drone drawing.')

        while not self.pen_client.wait_for_service(timeout_sec=1.0):
            self.get_logger().info('Waiting for /turtle1/set_pen service...')

    # ------------------------------------------------------------------
    # POSE CALLBACK
    # ------------------------------------------------------------------
    def pose_callback(self, msg: Pose):
       
        self.pose = msg

    # ------------------------------------------------------------------
    # PEN CONTROL
    # ------------------------------------------------------------------
    def set_pen(self, r, g, b, width, off):
    
        request = SetPen.Request()
        request.r = r
        request.g = g
        request.b = b
        request.width = width
        request.off = off

        future = self.pen_client.call_async(request)
        rclpy.spin_until_future_complete(self, future)

    # ------------------------------------------------------------------
    # BASIC MOVEMENT HELPERS
    # ------------------------------------------------------------------
    def stop_robot(self):
        
        twist = Twist()
        twist.linear.x = 0.0
        twist.angular.z = 0.0
        self.cmd_vel_pub.publish(twist)

    @staticmethod
    def normalize_angle(angle):
       
        while angle > math.pi:
            angle -= 2.0 * math.pi
        while angle < -math.pi:
            angle += 2.0 * math.pi
        return angle

    # ------------------------------------------------------------------
    # MOVE TO A TARGET POINT (using distance formula + atan2)
    # ------------------------------------------------------------------
    def move_to(self, target_x, target_y):
       
        twist = Twist()

        while rclpy.ok():
            rclpy.spin_once(self, timeout_sec=0.05)

            dx = target_x - self.pose.x
            dy = target_y - self.pose.y
            target_angle = math.atan2(dy, dx)
            angle_error = self.normalize_angle(target_angle - self.pose.theta)

            if abs(angle_error) < 0.02:
                break

            twist.linear.x = 0.0
            twist.angular.z = 4.0 * angle_error
            self.cmd_vel_pub.publish(twist)

        self.stop_robot()

        while rclpy.ok():
            rclpy.spin_once(self, timeout_sec=0.05)

            dx = target_x - self.pose.x
            dy = target_y - self.pose.y
            distance = math.sqrt(dx * dx + dy * dy)
            target_angle = math.atan2(dy, dx)
            angle_error = self.normalize_angle(target_angle - self.pose.theta)

            if distance < 0.1:
                break

            twist.linear.x = min(1.5 * distance, 2.0)
 
            twist.angular.z = 4.0 * angle_error
            self.cmd_vel_pub.publish(twist)

        self.stop_robot()

    # ------------------------------------------------------------------
    # DRAW A CIRCLE (propeller)
    # ------------------------------------------------------------------
    def draw_circle(self, radius):
        
        twist = Twist()
    
        linear_speed = 1.0
        angular_speed = linear_speed / radius  # v = w * r  ->  w = v / r

        twist.linear.x = linear_speed
        twist.angular.z = angular_speed

        time_for_full_circle = (2.0 * math.pi) / angular_speed

        start_time = self.get_clock().now().nanoseconds / 1e9
        while rclpy.ok():
            elapsed_time = (self.get_clock().now().nanoseconds / 1e9) - start_time
            if elapsed_time >= time_for_full_circle:
                break
            self.cmd_vel_pub.publish(twist)
            rclpy.spin_once(self, timeout_sec=0.02)

        self.stop_robot()

    # ------------------------------------------------------------------
    # MAIN DRAWING SEQUENCE (simple state machine)
    # ------------------------------------------------------------------
    def draw_drone(self):

        circle_start_points = [(1.6, 2.9), (3.0, 7.9), (7.8, 7.0), (7.0, 2.2)]
        circle_radius = 1.0

        diamond_vertices = [(3.0, 5.0), (5.0, 7.0), (7.0, 5.0), (5.0, 3.0), (3.0, 5.0)]

        arms = [
            ((4.0, 6.0), (2.0, 8.0)),
            ((6.0, 6.0), (8.0, 8.0)),
            ((6.0, 4.0), (8.0, 2.0)),
            ((4.0, 4.0), (2.0, 2.0)),
        ]

        for (start_x, start_y) in circle_start_points:
            self.set_pen(255, 255, 255, 3, 1)
            self.move_to(start_x, start_y)

            self.set_pen(255, 255, 255, 3, 0)
            self.draw_circle(circle_radius)

        self.set_pen(255, 255, 255, 3, 1)
        self.move_to(diamond_vertices[0][0], diamond_vertices[0][1])

        self.set_pen(255, 255, 255, 3, 0)
        for (vx, vy) in diamond_vertices[1:]:
            self.move_to(vx, vy)

        for (vertex, propeller_center) in arms:
            self.set_pen(255, 255, 255, 3, 1)
            self.move_to(vertex[0], vertex[1])

            self.set_pen(255, 255, 255, 3, 0)
            self.move_to(propeller_center[0], propeller_center[1])

        self.set_pen(255, 255, 255, 3, 1)
        self.move_to(5.0, 5.0)

        self.stop_robot()
        self.get_logger().info('Drone drawing complete!')


def main(args=None):
   
    rclpy.init(args=args)

    node = DrawDroneNode()

    try:
        node.draw_drone()
    finally:

        node.stop_robot()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
