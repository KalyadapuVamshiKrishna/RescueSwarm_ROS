import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from std_msgs.msg import String, Float32
from geometry_msgs.msg import Point
from cv_bridge import CvBridge
import cv2
import numpy as np


class AiNode(Node):
    def __init__(self):
        super().__init__('ai_node')
        self.bridge = CvBridge()
        self.image_sub = self.create_subscription(Image, '/camera/image_raw', self.image_callback, 10)
        self.detection_pub = self.create_publisher(String, '/ai/detection', 10)
        self.confidence_pub = self.create_publisher(Float32, '/ai/confidence', 10)
        self.target_pub = self.create_publisher(Point, '/ai/target_coordinates', 10)
        self.warning_pub = self.create_publisher(String, '/ai/warnings', 10)
        self.last_image_time = self.get_clock().now()
        self.watchdog = self.create_timer(1.0, self.check_camera_alive)
        self.get_logger().info('AI node started (placeholder detector)')

    def check_camera_alive(self):
        age = (self.get_clock().now() - self.last_image_time).nanoseconds / 1e9
        if age > 3.0:
            warn = String()
            warn.data = f'WARNING: camera feed lost — no image for {age:.1f}s'
            self.warning_pub.publish(warn)
            self.get_logger().warning(warn.data)

    def image_callback(self, msg):
        self.last_image_time = self.get_clock().now()
        frame = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
        hsv = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)
        lower_green = np.array([40, 100, 100])
        upper_green = np.array([80, 255, 255])
        mask = cv2.inRange(hsv, lower_green, upper_green)
        contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)

        detection_msg = String()
        confidence_msg = Float32()
        target_msg = Point()

        if contours:
            largest = max(contours, key=cv2.contourArea)
            area = cv2.contourArea(largest)
            frame_area = frame.shape[0] * frame.shape[1]
            M = cv2.moments(largest)
            cx = M['m10'] / M['m00'] if M['m00'] != 0 else 0.0
            cy = M['m01'] / M['m00'] if M['m00'] != 0 else 0.0
            detection_msg.data = 'TARGET_DETECTED'
            confidence_msg.data = min(area / frame_area * 20.0, 1.0)
            target_msg.x = float(cx)
            target_msg.y = float(cy)
        else:
            detection_msg.data = 'NO_DETECTION'
            confidence_msg.data = 0.0

        self.detection_pub.publish(detection_msg)
        self.confidence_pub.publish(confidence_msg)
        self.target_pub.publish(target_msg)


def main(args=None):
    rclpy.init(args=args)
    node = AiNode()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
