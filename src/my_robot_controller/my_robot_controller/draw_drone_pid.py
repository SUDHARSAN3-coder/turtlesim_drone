#!/usr/bin/env python3
"""
DrawDronePid - completed from the provided skeleton.
 
Structure kept from the skeleton:
    - class DrawDronePid
    - pose_callback, normalize_angle, set_pen, move_to, draw_circle,
      draw_square, draw_arms, draw_drone, main
    - self.state drives draw_drone(), which is bound to a ROS timer
 
What was fixed / completed:
    - draw_drone() is now called by a fast (50 Hz) timer instead of
      1.0s, since it needs to run every control tick, not once a second.
    - move_to() now does ONE PID control step per call (per tick) and
      reports completion instead of trying to loop internally.
    - draw_circle() / draw_square() / draw_arms() are now real
      non-blocking phase handlers with their own small sub-state, each
      advanced a step at a time from draw_drone().
    - set_pen() is now async + polled (no rclpy.spin_until_future_complete,
      which would block the executor).
    - No while loops, no for loops, no comprehensions anywhere.
"""
 
import math
import rclpy
from rclpy.node import Node
 
from geometry_msgs.msg import Twist
from turtlesim.msg import Pose
from turtlesim.srv import SetPen
 
 
class DrawDronePid(Node):
 
    def __init__(self):
        super().__init__('draw_drone_pid')
        self.get_logger().info("Node started")
 
        self.cmd_vel_pub = self.create_publisher(Twist, '/turtle1/cmd_vel', 10)
        self.pose_sub = self.create_subscription(Pose, '/turtle1/pose', self.pose_callback, 10)
        self.pen_client = self.create_client(SetPen, '/turtle1/set_pen')
 
        self.pose = None
 
        # ---- PID gains (linear speed) ----
        self.kp = 1.5
        self.ki = 0.0
        self.kd = 0.3
        self.integral = 0.0
        self.previous_error = 0.0
 
        # ---- P gain (heading) ----
        self.kp_ang = 4.0
 
        # Control loop period
        self.dt = 0.02  # 50 Hz
 
        # Current move_to() target
        self.target_x = 0.0
        self.target_y = 0.0
 
        # Pending async pen request
        self.pen_future = None
 
        # ---- Circle phase data ----
        self.circle_points = [(1.6, 2.9), (3.0, 7.9), (7.8, 7.0), (7.0, 2.2)]
        self.circle_radius = 1.0
        self.circle_index = 0
        self.circle_step = "pen_up"          # pen_up -> move -> pen_down -> spin -> next
        self.circle_start_time = None
        self.circle_duration = None
        self.circle_linear_speed = 1.0
        self.circle_angular_speed = 1.0
 
        # ---- Square (diamond body) phase data ----
        # index 0 is reached with pen up, 1..4 are drawn with pen down
        self.square_points = [(3.0, 5.0), (5.0, 7.0), (7.0, 5.0), (5.0, 3.0), (3.0, 5.0)]
        self.square_index = 0
        self.square_step = "pen_up"          # pen_up -> move -> pen_down -> draw -> done
 
        # ---- Arms phase data ----
        self.arm_vertices = [(4.0, 6.0), (6.0, 6.0), (6.0, 4.0), (4.0, 4.0)]
        self.arm_centers = [(2.0, 8.0), (8.0, 8.0), (8.0, 2.0), (2.0, 2.0)]
        self.arm_index = 0
        self.arm_step = "pen_up"             # pen_up -> move_vertex -> pen_down -> move_edge -> next
 
        # ---- Return to center phase data ----
        self.return_step = "pen_up"          # pen_up -> waiting_pen_up -> move -> done
 
        # Top level state machine
        self.state = "init"
 
        # draw_drone() IS the control loop - runs every tick, never blocks.
        self.create_timer(self.dt, self.draw_drone)
 
    # ------------------------------------------------------------------
    # POSE CALLBACK
    # ------------------------------------------------------------------
    def pose_callback(self, msg: Pose):
        self.pose = msg
 
    # ------------------------------------------------------------------
    # HELPERS
    # ------------------------------------------------------------------
    @staticmethod
    def normalize_angle(angle):
        return (angle + math.pi) % (2 * math.pi) - math.pi
 
    def stop_robot(self):
        self.cmd_vel_pub.publish(Twist())
 
    # ------------------------------------------------------------------
    # PEN CONTROL (async, polled - never blocks the executor)
    # ------------------------------------------------------------------
    def set_pen(self, r, g, b, width, off):
        request = SetPen.Request()
        request.r = r
        request.g = g
        request.b = b
        request.width = width
        request.off = off
        self.pen_future = self.pen_client.call_async(request)
 
    def pen_request_done(self):
        if self.pen_future is None:
            return True
        if self.pen_future.done():
            self.pen_future = None
            return True
        return False
 
    # ------------------------------------------------------------------
    # MOVE TO TARGET - one PID control step per call.
    # Returns True once the target has been reached, False otherwise.
    # ------------------------------------------------------------------
    def move_to(self):
        dx = self.target_x - self.pose.x
        dy = self.target_y - self.pose.y
        distance = math.sqrt(dx * dx + dy * dy)
        target_angle = math.atan2(dy, dx)
        angle_error = self.normalize_angle(target_angle - self.pose.theta)
 
        if distance < 0.05:
            self.stop_robot()
            self.integral = 0.0
            self.previous_error = 0.0
            return True
 
        twist = Twist()
 
        if abs(angle_error) > 0.02:
            # Rotate toward the target first - stay tightly aligned
            # before driving forward so lines come out straight.
            twist.linear.x = 0.0
        else:
            error = distance
            self.integral += error * self.dt
            derivative = (error - self.previous_error) / self.dt
            output = (
                self.kp * error
                + self.ki * self.integral
                + self.kd * derivative
            )
            twist.linear.x = min(output, 2.0)
            self.previous_error = error
 
        twist.angular.z = self.kp_ang * angle_error
        self.cmd_vel_pub.publish(twist)
        return False
 
    # ------------------------------------------------------------------
    # DRAW A CIRCLE (propeller) - one non-blocking phase step per call.
    # Advances self.circle_index / self.circle_step; does not loop.
    # ------------------------------------------------------------------
    def draw_circle(self):
        if self.circle_step == "pen_up":
            self.set_pen(255, 255, 255, 3, 1)
            self.circle_step = "waiting_pen_up"
            return
 
        if self.circle_step == "waiting_pen_up":
            if self.pen_request_done():
                start_x, start_y = self.circle_points[self.circle_index]
                self.target_x = start_x
                self.target_y = start_y
                self.circle_step = "move_to_start"
            return
 
        if self.circle_step == "move_to_start":
            if self.move_to():
                self.circle_step = "pen_down"
            return
 
        if self.circle_step == "pen_down":
            self.set_pen(255, 255, 255, 3, 0)
            self.circle_step = "waiting_pen_down"
            return
 
        if self.circle_step == "waiting_pen_down":
            if self.pen_request_done():
                self.circle_angular_speed = self.circle_linear_speed / self.circle_radius
                self.circle_duration = (2.0 * math.pi) / self.circle_angular_speed
                self.circle_start_time = self.get_clock().now().nanoseconds / 1e9
                self.circle_step = "spinning"
            return
 
        if self.circle_step == "spinning":
            elapsed = (self.get_clock().now().nanoseconds / 1e9) - self.circle_start_time
            if elapsed >= self.circle_duration:
                self.stop_robot()
                self.circle_index += 1
                self.circle_step = "pen_up"
                if self.circle_index >= 4:
                    self.state = "square"
                return
            twist = Twist()
            twist.linear.x = self.circle_linear_speed
            twist.angular.z = self.circle_angular_speed
            self.cmd_vel_pub.publish(twist)
            return
 
    # ------------------------------------------------------------------
    # DRAW A SQUARE / DIAMOND BODY - one non-blocking phase step per call.
    # ------------------------------------------------------------------
    def draw_square(self):
        if self.square_step == "pen_up":
            self.set_pen(255, 255, 255, 3, 1)
            self.square_step = "waiting_pen_up"
            return
 
        if self.square_step == "waiting_pen_up":
            if self.pen_request_done():
                start_x, start_y = self.square_points[0]
                self.target_x = start_x
                self.target_y = start_y
                self.square_step = "move_to_start"
            return
 
        if self.square_step == "move_to_start":
            if self.move_to():
                self.square_index = 1
                self.square_step = "pen_down"
            return
 
        if self.square_step == "pen_down":
            self.set_pen(255, 255, 255, 3, 0)
            self.square_step = "waiting_pen_down"
            return
 
        if self.square_step == "waiting_pen_down":
            if self.pen_request_done():
                vx, vy = self.square_points[self.square_index]
                self.target_x = vx
                self.target_y = vy
                self.square_step = "drawing"
            return
 
        if self.square_step == "drawing":
            if self.move_to():
                self.square_index += 1
                if self.square_index >= len(self.square_points):
                    self.state = "arms"
                    return
                next_x, next_y = self.square_points[self.square_index]
                self.target_x = next_x
                self.target_y = next_y
            return
 
    # ------------------------------------------------------------------
    # DRAW THE ARMS - one non-blocking phase step per call.
    # ------------------------------------------------------------------
    def draw_arms(self):
        if self.arm_step == "pen_up":
            self.set_pen(255, 255, 255, 3, 1)
            self.arm_step = "waiting_pen_up"
            return
 
        if self.arm_step == "waiting_pen_up":
            if self.pen_request_done():
                vx, vy = self.arm_vertices[self.arm_index]
                self.target_x = vx
                self.target_y = vy
                self.arm_step = "move_to_vertex"
            return
 
        if self.arm_step == "move_to_vertex":
            if self.move_to():
                self.arm_step = "pen_down"
            return
 
        if self.arm_step == "pen_down":
            self.set_pen(255, 255, 255, 3, 0)
            self.arm_step = "waiting_pen_down"
            return
 
        if self.arm_step == "waiting_pen_down":
            if self.pen_request_done():
                cx, cy = self.arm_centers[self.arm_index]
                self.target_x = cx
                self.target_y = cy
                self.arm_step = "move_to_center"
            return
 
        if self.arm_step == "move_to_center":
            if self.move_to():
                self.arm_index += 1
                self.arm_step = "pen_up"
                if self.arm_index >= 4:
                    self.state = "return_center"
            return
 
    # ------------------------------------------------------------------
    # MAIN DRAWING SEQUENCE (state machine, driven by the timer)
    # ------------------------------------------------------------------
    def draw_drone(self):
        if self.state == "init":
            if self.pose is None:
                return  # still waiting for the first pose message
            if not self.pen_client.service_is_ready():
                return  # still waiting for the set_pen service
            self.state = "circles"
            return
 
        if self.state == "circles":
            self.draw_circle()
            return
 
        if self.state == "square":
            self.draw_square()
            return
 
        if self.state == "arms":
            self.draw_arms()
            return
 
        if self.state == "return_center":
            if self.return_step == "pen_up":
                self.set_pen(255, 255, 255, 3, 1)
                self.return_step = "waiting_pen_up"
                return
 
            if self.return_step == "waiting_pen_up":
                if self.pen_request_done():
                    self.target_x = 5.0
                    self.target_y = 5.0
                    self.return_step = "moving"
                return
 
            if self.return_step == "moving":
                if self.move_to():
                    self.state = "done"
                return
 
        if self.state == "done":
            self.stop_robot()
            self.get_logger().info('Drone drawing complete!')
            self.state = "finished"
            return
 
        # state == "finished": nothing left to do each tick.
 
 
def main(args=None):
    rclpy.init(args=args)
    node = None
 
    try:
        node = DrawDronePid()
        rclpy.spin(node)
    except Exception as e:
        print(f"Error: {e}")
    finally:
        if node is not None:
            node.stop_robot()
            node.destroy_node()
        rclpy.shutdown()
 
 
if __name__ == '__main__':
    main()
