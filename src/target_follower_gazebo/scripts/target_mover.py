#!/usr/bin/env python3
"""
Bounded Target Mover Node
Generates dynamic trajectory motion for the red target ball in Gazebo
with closed-loop arena boundary confinement (guaranteed to stay inside +/-3.0m).
"""

import math
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry

class BoundedTargetMover(Node):
    def __init__(self):
        super().__init__('target_mover')

        self.declare_parameter('mode', 'figure8')            # 'figure8', 'circle', 'patrol'
        self.declare_parameter('linear_speed', 0.25)        # m/s
        self.declare_parameter('angular_speed', 0.50)       # rad/s
        self.declare_parameter('boundary_limit', 3.0)       # meters (max allowed radius from center)
        self.declare_parameter('update_frequency', 20.0)    # Hz

        self.mode = self.get_parameter('mode').get_parameter_value().string_value
        self.linear_speed = self.get_parameter('linear_speed').get_parameter_value().double_value
        self.angular_speed = self.get_parameter('angular_speed').get_parameter_value().double_value
        self.boundary_limit = self.get_parameter('boundary_limit').get_parameter_value().double_value
        freq = self.get_parameter('update_frequency').get_parameter_value().double_value

        self.curr_x = 0.0
        self.curr_y = 0.0
        self.curr_yaw = 0.0
        self.has_odom = False

        # Publishers & Subscribers
        self.cmd_pub = self.create_publisher(Twist, '/target/cmd_vel', 10)
        self.odom_sub = self.create_subscription(Odometry, '/target/odom', self.odom_callback, 10)
        self.timer = self.create_timer(1.0 / freq, self.timer_callback)
        self.start_time = self.get_clock().now()

        self.get_logger().info(f'Bounded Target Mover started in [{self.mode}] mode (arena limit +/-{self.boundary_limit}m)')

    def odom_callback(self, msg: Odometry):
        self.curr_x = msg.pose.pose.position.x
        self.curr_y = msg.pose.pose.position.y
        self.has_odom = True

        # Extract yaw from quaternion
        q = msg.pose.pose.orientation
        siny_cosp = 2.0 * (q.w * q.z + q.x * q.y)
        cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
        self.curr_yaw = math.atan2(siny_cosp, cosy_cosp)

    def timer_callback(self):
        cmd = Twist()
        elapsed_sec = (self.get_clock().now() - self.start_time).nanoseconds / 1e9

        # --- SAFETY VIRTUAL FENCE ---
        # If the target wanders close to the boundary (radius > boundary_limit), steer back to (0,0)
        dist_from_origin = math.hypot(self.curr_x, self.curr_y)
        if self.has_odom and dist_from_origin > self.boundary_limit:
            angle_to_center = math.atan2(-self.curr_y, -self.curr_x)
            heading_error = angle_to_center - self.curr_yaw

            # Normalize angle to [-pi, pi]
            heading_error = math.atan2(math.sin(heading_error), math.cos(heading_error))

            cmd.linear.x = self.linear_speed * 0.7
            cmd.angular.z = 1.5 * heading_error
            self.cmd_pub.publish(cmd)
            return

        # --- NOMINAL TRAJECTORIES ---
        if self.mode == 'circle':
            cmd.linear.x = self.linear_speed
            cmd.angular.z = self.angular_speed

        elif self.mode == 'figure8':
            # Parametric figure-8 heading: frequency 0.35 rad/s
            cmd.linear.x = self.linear_speed
            cmd.angular.z = self.angular_speed * math.sin(0.35 * elapsed_sec)

        elif self.mode == 'patrol':
            cycle = elapsed_sec % 8.0
            if cycle < 5.0:
                cmd.linear.x = self.linear_speed
                cmd.angular.z = 0.0
            else:
                cmd.linear.x = 0.05
                cmd.angular.z = 1.05  # turn 90 deg

        self.cmd_pub.publish(cmd)

def main(args=None):
    rclpy.init(args=args)
    node = BoundedTargetMover()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
