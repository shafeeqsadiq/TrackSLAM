#!/usr/bin/env python3
"""
Visual Target Tracker Node (Perception Layer)
Processes camera frames using OpenCV and cv_bridge to detect a target object (red ball),
extracts centroid and bounding box features, and publishes tracking telemetry.
"""

import time
import math
import numpy as np
import cv2
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from cv_bridge import CvBridge, CvBridgeError
from target_follower_msgs.msg import TargetTrackingError

class VisualTargetTracker(Node):
    def __init__(self):
        super().__init__('visual_target_tracker')

        # Declare configurable parameters with defaults
        self.declare_parameter('image_topic', '/camera/image_raw')
        self.declare_parameter('debug_image_topic', '/camera/debug_image')
        self.declare_parameter('tracking_error_topic', '/target/tracking_error')
        
        # Color thresholding ranges (HSV for bright red target)
        self.declare_parameter('hsv_h_low_1', 0)
        self.declare_parameter('hsv_h_high_1', 10)
        self.declare_parameter('hsv_h_low_2', 170)
        self.declare_parameter('hsv_h_high_2', 180)
        self.declare_parameter('hsv_s_low', 120)
        self.declare_parameter('hsv_s_high', 255)
        self.declare_parameter('hsv_v_low', 70)
        self.declare_parameter('hsv_v_high', 255)

        # Target physical properties for distance estimation
        self.declare_parameter('target_real_diameter_m', 0.30)
        self.declare_parameter('focal_length_px', 554.25)
        self.declare_parameter('min_contour_area_px', 100.0)

        # Retrieve parameters
        self.image_topic = self.get_parameter('image_topic').get_parameter_value().string_value
        self.debug_image_topic = self.get_parameter('debug_image_topic').get_parameter_value().string_value
        self.tracking_error_topic = self.get_parameter('tracking_error_topic').get_parameter_value().string_value
        self.target_real_diameter = self.get_parameter('target_real_diameter_m').get_parameter_value().double_value
        self.focal_length_px = self.get_parameter('focal_length_px').get_parameter_value().double_value
        self.min_contour_area = self.get_parameter('min_contour_area_px').get_parameter_value().double_value

        self.bridge = CvBridge()
        
        # Subscribers & Publishers
        self.image_sub = self.create_subscription(
            Image,
            self.image_topic,
            self.image_callback,
            10
        )

        self.error_pub = self.create_publisher(
            TargetTrackingError,
            self.tracking_error_topic,
            10
        )

        self.debug_img_pub = self.create_publisher(
            Image,
            self.debug_image_topic,
            10
        )

        self.prev_time = time.time()
        self.fps = 0.0

        self.get_logger().info(
            f'Visual Target Tracker initialized. Subscribed to [{self.image_topic}], '
            f'publishing telemetry to [{self.tracking_error_topic}]'
        )

    def image_callback(self, msg: Image):
        # Calculate processing FPS
        curr_time = time.time()
        dt = curr_time - self.prev_time
        if dt > 0:
            self.fps = 0.9 * self.fps + 0.1 * (1.0 / dt)
        self.prev_time = curr_time

        try:
            cv_image = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
        except CvBridgeError as e:
            self.get_logger().error(f'cv_bridge conversion error: {e}')
            return

        h, w, _ = cv_image.shape
        center_x = w / 2.0
        center_y = h / 2.0

        # Step 1: Pre-filtering with Gaussian Blur
        blurred = cv2.GaussianBlur(cv_image, (9, 9), 2.0)

        # Step 2: Convert to HSV color space
        hsv = cv2.cvtColor(blurred, cv2.COLOR_BGR2HSV)

        # Step 3: Fetch dynamic HSV bounds
        h1_l = self.get_parameter('hsv_h_low_1').get_parameter_value().integer_value
        h1_h = self.get_parameter('hsv_h_high_1').get_parameter_value().integer_value
        h2_l = self.get_parameter('hsv_h_low_2').get_parameter_value().integer_value
        h2_h = self.get_parameter('hsv_h_high_2').get_parameter_value().integer_value
        s_l = self.get_parameter('hsv_s_low').get_parameter_value().integer_value
        s_h = self.get_parameter('hsv_s_high').get_parameter_value().integer_value
        v_l = self.get_parameter('hsv_v_low').get_parameter_value().integer_value
        v_h = self.get_parameter('hsv_v_high').get_parameter_value().integer_value

        # Dual HSV masking for red hue wrap-around
        lower_red_1 = np.array([h1_l, s_l, v_l])
        upper_red_1 = np.array([h1_h, s_h, v_h])
        lower_red_2 = np.array([h2_l, s_l, v_l])
        upper_red_2 = np.array([h2_h, s_h, v_h])

        mask1 = cv2.inRange(hsv, lower_red_1, upper_red_1)
        mask2 = cv2.inRange(hsv, lower_red_2, upper_red_2)
        mask = cv2.bitwise_or(mask1, mask2)

        # Step 4: Morphological noise cleanup
        kernel = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (5, 5))
        mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, kernel, iterations=2)
        mask = cv2.morphologyEx(mask, cv2.MORPH_DILATE, kernel, iterations=2)

        # Step 5: Find Contours
        contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)

        target_detected = False
        target_msg = TargetTrackingError()
        target_msg.header = msg.header
        target_msg.image_width = w
        target_msg.image_height = h

        debug_image = cv_image.copy()

        # Draw optical center crosshairs
        cv2.line(debug_image, (int(center_x), 0), (int(center_x), h), (80, 80, 80), 1)
        cv2.line(debug_image, (0, int(center_y)), (w, int(center_y)), (80, 80, 80), 1)

        if contours:
            largest_contour = max(contours, key=cv2.contourArea)
            area = cv2.contourArea(largest_contour)

            if area >= self.min_contour_area:
                moments = cv2.moments(largest_contour)
                if moments['m00'] > 0:
                    cx = moments['m10'] / moments['m00']
                    cy = moments['m01'] / moments['m00']

                    # Bounding Box
                    bx, by, bw, bh = cv2.boundingRect(largest_contour)
                    
                    # Normalized errors in [-1.0, 1.0]
                    norm_x_error = (cx - center_x) / center_x
                    norm_y_error = (cy - center_y) / center_y
                    area_fraction = float(bw * bh) / float(w * h)

                    # Distance & Angle estimation via pinhole model
                    # Diameter px approx = max(bw, bh)
                    dia_px = max(bw, bh)
                    estimated_dist = (self.target_real_diameter * self.focal_length_px) / float(dia_px)
                    estimated_angle = math.atan2(cx - center_x, self.focal_length_px)

                    target_detected = True
                    target_msg.target_detected = True
                    target_msg.x_error = float(norm_x_error)
                    target_msg.y_error = float(norm_y_error)
                    target_msg.bbox_x = float(bx)
                    target_msg.bbox_y = float(by)
                    target_msg.bbox_width = float(bw)
                    target_msg.bbox_height = float(bh)
                    target_msg.bbox_area = float(bw * bh)
                    target_msg.area_fraction = float(area_fraction)
                    target_msg.estimated_distance = float(estimated_dist)
                    target_msg.estimated_angle = float(estimated_angle)

                    # --- Render Visual Debug HUD ---
                    # Bounding box
                    cv2.rectangle(debug_image, (bx, by), (bx + bw, by + bh), (0, 255, 0), 2)
                    # Centroid point
                    cv2.circle(debug_image, (int(cx), int(cy)), 6, (0, 0, 255), -1)
                    # Target vector line
                    cv2.line(debug_image, (int(center_x), int(center_y)), (int(cx), int(cy)), (0, 255, 255), 2)

                    # Telemetry labels
                    cv2.putText(
                        debug_image,
                        f"TARGET LOCKED [d={estimated_dist:.2f}m, angle={math.degrees(estimated_angle):.1f}deg]",
                        (bx, max(20, by - 10)),
                        cv2.FONT_HERSHEY_SIMPLEX,
                        0.55,
                        (0, 255, 0),
                        2
                    )

        if not target_detected:
            target_msg.target_detected = False
            target_msg.x_error = 0.0
            target_msg.y_error = 0.0
            target_msg.bbox_area = 0.0
            target_msg.area_fraction = 0.0
            target_msg.estimated_distance = 0.0
            target_msg.estimated_angle = 0.0

            cv2.putText(
                debug_image,
                "SEARCHING FOR TARGET...",
                (20, 40),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.7,
                (0, 0, 255),
                2
            )

        # Global HUD overlay (FPS & Error stats)
        status_color = (0, 255, 0) if target_detected else (0, 0, 255)
        cv2.putText(
            debug_image,
            f"FPS: {self.fps:.1f} | Tracking: {'LOCKED' if target_detected else 'LOST'}",
            (20, h - 20),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.55,
            status_color,
            2
        )
        if target_detected:
            cv2.putText(
                debug_image,
                f"Err X: {target_msg.x_error:+.3f} | Area: {target_msg.area_fraction*100:.1f}%",
                (w - 280, h - 20),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.55,
                (255, 255, 255),
                2
            )

        # Publish telemetry and debug image
        self.error_pub.publish(target_msg)

        try:
            debug_msg = self.bridge.cv2_to_imgmsg(debug_image, encoding='bgr8')
            debug_msg.header = msg.header
            self.debug_img_pub.publish(debug_msg)
        except CvBridgeError as e:
            self.get_logger().error(f'Failed to publish debug image: {e}')

def main(args=None):
    rclpy.init(args=args)
    node = VisualTargetTracker()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
