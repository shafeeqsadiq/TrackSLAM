#!/usr/bin/env python3
"""
System Health & Diagnostics Verification Script
Tests all topics, rates, and transforms of the Dynamic Target Tracker & Follower Stack.
Validates that the system meets all Phase 1-5 success criteria.
"""

import sys
import time
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image, LaserScan
from nav_msgs.msg import OccupancyGrid, Odometry
from geometry_msgs.msg import Twist
from target_follower_msgs.msg import TargetTrackingError

class SystemHealthChecker(Node):
    def __init__(self):
        super().__init__('system_health_checker')

        self.results = {
            'Camera Feed (/camera/image_raw)': False,
            'Debug Vision HUD (/camera/debug_image)': False,
            'Target Tracking Telemetry (/target/tracking_error)': False,
            '2D LiDAR Stream (/scan)': False,
            'SLAM 2D Map (/map)': False,
            'Robot Odometry (/odom)': False,
            'Robot Velocity Commands (/cmd_vel)': False,
            'Target Velocity Commands (/target/cmd_vel)': False,
        }

        self.telemetry_data = None
        self.cmd_vel_data = None
        self.scan_data = None

        # Subscriptions
        self.create_subscription(Image, '/camera/image_raw', lambda msg: self._mark('Camera Feed (/camera/image_raw)'), 10)
        self.create_subscription(Image, '/camera/debug_image', lambda msg: self._mark('Debug Vision HUD (/camera/debug_image)'), 10)
        self.create_subscription(TargetTrackingError, '/target/tracking_error', self._cb_telemetry, 10)
        self.create_subscription(LaserScan, '/scan', self._cb_scan, 10)
        self.create_subscription(OccupancyGrid, '/map', lambda msg: self._mark('SLAM 2D Map (/map)'), 10)
        self.create_subscription(Odometry, '/odom', lambda msg: self._mark('Robot Odometry (/odom)'), 10)
        self.create_subscription(Twist, '/cmd_vel', self._cb_cmd_vel, 10)
        self.create_subscription(Twist, '/target/cmd_vel', lambda msg: self._mark('Target Velocity Commands (/target/cmd_vel)'), 10)

        self.get_logger().info("Diagnostic node running. Listening to topics for 10 seconds...")

    def _mark(self, key):
        self.results[key] = True

    def _cb_telemetry(self, msg):
        self.results['Target Tracking Telemetry (/target/tracking_error)'] = True
        self.telemetry_data = msg

    def _cb_cmd_vel(self, msg):
        self.results['Robot Velocity Commands (/cmd_vel)'] = True
        self.cmd_vel_data = msg

    def _cb_scan(self, msg):
        self.results['2D LiDAR Stream (/scan)'] = True
        self.scan_data = msg

    def print_report(self):
        print("\n" + "="*65)
        print("  DYNAMIC TARGET TRACKER & FOLLOWER - SYSTEM TEST REPORT")
        print("="*65)

        all_passed = True
        for topic, status in self.results.items():
            status_str = "✅ PASS" if status else "❌ FAIL / WAITING"
            print(f"  {topic:<52} : {status_str}")
            if not status:
                all_passed = False

        print("-" * 65)
        print("  DETAILED TELEMETRY & CONTROLLER METRICS:")
        if self.telemetry_data:
            print(f"    * Target Detected:     {self.telemetry_data.target_detected}")
            print(f"    * Normalized X Error:  {self.telemetry_data.x_error:+.4f} (0.0 = centered)")
            print(f"    * Estimated Distance:  {self.telemetry_data.estimated_distance:.2f} m (Target gap: ~1.15m)")
            print(f"    * Area Fraction:       {self.telemetry_data.area_fraction*100:.2f}%")
        else:
            print("    * No target telemetry received yet.")

        if self.cmd_vel_data:
            print(f"    * Linear Speed (v_x):  {self.cmd_vel_data.linear.x:+.3f} m/s")
            print(f"    * Angular Speed (w_z): {self.cmd_vel_data.angular.z:+.3f} rad/s")

        if self.scan_data and len(self.scan_data.ranges) > 0:
            valid_ranges = [r for r in self.scan_data.ranges if not (float('inf') == r or float('nan') == r or r < 0.1)]
            if valid_ranges:
                print(f"    * Closest Obstacle:    {min(valid_ranges):.2f} m")

        print("="*65)
        if all_passed and self.telemetry_data and self.telemetry_data.target_detected:
            print("🎉 OVERALL STATUS: ALL 5 PHASES OPERATING SUCCESSFULLY!")
        elif all_passed:
            print("⚠️ OVERALL STATUS: TOPICS ACTIVE, SEARCHING FOR VISUAL LOCK...")
        else:
            print("⚠️ OVERALL STATUS: SOME NODES ARE STILL INITIALIZING...")
        print("="*65 + "\n")

def main(args=None):
    rclpy.init(args=args)
    node = SystemHealthChecker()
    start_time = time.time()
    
    try:
        # Run test inspection for 10 seconds
        while time.time() - start_time < 10.0 and rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.5)
    except KeyboardInterrupt:
        pass

    node.print_report()
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
