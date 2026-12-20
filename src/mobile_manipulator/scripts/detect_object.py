#!/usr/bin/env python3
# Simple node that finds the red cube using OpenCV and checks its depth from the RGB-D camera.

import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from cv_bridge import CvBridge
from sensor_msgs.msg import Image
from geometry_msgs.msg import PointStamped


class CubeDetector(Node):
    def __init__(self):
        super().__init__('detect_object')
        self.bridge = CvBridge()
        self.depth_img = None

        self.create_subscription(Image, '/camera/image', self.on_rgb, 10)
        self.create_subscription(Image, '/camera/depth_image', self.on_depth, 10)

        self.target_pub = self.create_publisher(PointStamped, '/detected_object/point', 10)
        self.view_pub = self.create_publisher(Image, '/detected_object/debug_image', 10)
        self.get_logger().info('Cube detector started.')

    def on_depth(self, msg):
        try:
            self.depth_img = self.bridge.imgmsg_to_cv2(msg, desired_encoding='32FC1')
        except Exception as err:
            self.get_logger().warn(f'Could not read depth image: {err}')

    def on_rgb(self, msg):
        try:
            img = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
        except Exception as err:
            self.get_logger().warn(f'Could not read rgb image: {err}')
            return

        # Convert to HSV and pick out red pixels
        hsv = cv2.cvtColor(img, cv2.COLOR_BGR2HSV)
        low_red = cv2.inRange(hsv, np.array([0, 120, 70]), np.array([10, 255, 255]))
        high_red = cv2.inRange(hsv, np.array([170, 120, 70]), np.array([180, 255, 255]))
        mask = cv2.bitwise_or(low_red, high_red)

        # Clean up small noise spots
        k = np.ones((5, 5), np.uint8)
        mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, k)
        mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, k)

        contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        h, w, _ = img.shape
        mid_x = w / 2.0

        if contours:
            biggest = max(contours, key=cv2.contourArea)
            area = cv2.contourArea(biggest)
            if area > 120.0:
                x, y, bw, bh = cv2.boundingRect(biggest)
                cx = int(x + bw / 2)
                cy = int(y + bh / 2)

                # Read distance at the cube center (small 5x5 patch for stability)
                dist = -1.0
                if self.depth_img is not None:
                    dh, dw = self.depth_img.shape[:2]
                    py = min(max(int(cy * dh / h), 2), dh - 3)
                    px = min(max(int(cx * dw / w), 2), dw - 3)
                    patch = self.depth_img[py - 2:py + 3, px - 2:px + 3]
                    good = patch[np.isfinite(patch) & (patch > 0.08) & (patch < 8.0)]
                    if good.size > 0:
                        dist = float(np.median(good))

                # Publish: x = distance (m), y = left/right offset (-1 to 1), z = pixel area
                out = PointStamped()
                out.header = msg.header
                out.header.frame_id = 'camera_optical_link'
                out.point.x = dist
                out.point.y = float(cx - mid_x) / float(mid_x)
                out.point.z = float(area)
                self.target_pub.publish(out)

                # Draw box on debug feed for RViz
                cv2.rectangle(img, (x, y), (x + bw, y + bh), (0, 255, 0), 2)
                cv2.circle(img, (cx, cy), 4, (255, 255, 0), -1)
                text = f'cube {dist:.2f}m' if dist > 0 else 'cube'
                cv2.putText(img, text, (x, max(y - 10, 20)),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.55, (0, 255, 0), 2)

        cv2.line(img, (int(mid_x), 0), (int(mid_x), h), (200, 200, 200), 1)
        debug_msg = self.bridge.cv2_to_imgmsg(img, encoding='bgr8')
        debug_msg.header = msg.header
        self.view_pub.publish(debug_msg)


def main(args=None):
    rclpy.init(args=args)
    node = CubeDetector()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
