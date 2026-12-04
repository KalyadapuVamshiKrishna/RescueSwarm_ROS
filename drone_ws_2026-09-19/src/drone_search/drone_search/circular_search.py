#!/usr/bin/env python3

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy, DurabilityPolicy
from px4_msgs.msg import OffboardControlMode, TrajectorySetpoint, VehicleCommand, VehicleLocalPosition
from sensor_msgs.msg import Image
from cv_bridge import CvBridge
import math
import cv2
import numpy as np


class CircularSearch(Node):
    def __init__(self):
        super().__init__('circular_search')

        qos_profile = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            history=HistoryPolicy.KEEP_LAST,
            depth=1
        )

        # Publishers
        self.offboard_control_mode_publisher = self.create_publisher(
            OffboardControlMode, '/fmu/in/offboard_control_mode', qos_profile)
        self.trajectory_setpoint_publisher = self.create_publisher(
            TrajectorySetpoint, '/fmu/in/trajectory_setpoint', qos_profile)
        self.vehicle_command_publisher = self.create_publisher(
            VehicleCommand, '/fmu/in/vehicle_command', qos_profile)

        # Subscribers
        self.vehicle_local_position_subscriber = self.create_subscription(
            VehicleLocalPosition, '/fmu/out/vehicle_local_position',
            self.vehicle_local_position_callback, qos_profile)

        self.image_subscriber = self.create_subscription(
            Image, '/camera/image', self.image_callback, 10)

        # Parameters
        self.radius = 15.0
        self.altitude = -5.0
        self.angular_speed = 0.3
        self.detection_radius = 2.0

        # State
        self.current_position = [0.0, 0.0, 0.0]
        self.theta = 0.0
        self.offboard_setpoint_counter = 0
        self.people_positions = [(10, 0), (-10, 0), (0, 10), (0, -10), (0, 0)]
        self.detected_people = set()

        # Camera
        self.bridge = CvBridge()
        self.latest_frame = None

        # Timer
        self.timer = self.create_timer(0.1, self.timer_callback)

        self.get_logger().info('Circular search node started. Waiting for camera...')

    def vehicle_local_position_callback(self, msg):
        self.current_position = [msg.x, msg.y, msg.z]

    def image_callback(self, msg):
        try:
            self.latest_frame = self.bridge.imgmsg_to_cv2(msg, 'bgr8')
        except Exception as e:
            self.get_logger().warn(f'Image conversion failed: {e}')

    def publish_offboard_control_mode(self):
        msg = OffboardControlMode()
        msg.position = True
        msg.timestamp = int(self.get_clock().now().nanoseconds / 1000)
        self.offboard_control_mode_publisher.publish(msg)

    def publish_trajectory_setpoint(self):
        msg = TrajectorySetpoint()
        msg.position = [
            self.radius * math.cos(self.theta),
            self.radius * math.sin(self.theta),
            self.altitude
        ]
        msg.yaw = 0.0
        msg.timestamp = int(self.get_clock().now().nanoseconds / 1000)
        self.trajectory_setpoint_publisher.publish(msg)

    def publish_vehicle_command(self, command, **params):
        msg = VehicleCommand()
        msg.command = command
        msg.param1 = params.get("param1", 0.0)
        msg.param2 = params.get("param2", 0.0)
        msg.target_system = 1
        msg.target_component = 1
        msg.source_system = 1
        msg.source_component = 1
        msg.from_external = True
        msg.timestamp = int(self.get_clock().now().nanoseconds / 1000)
        self.vehicle_command_publisher.publish(msg)

    def arm(self):
        self.publish_vehicle_command(
            VehicleCommand.VEHICLE_CMD_COMPONENT_ARM_DISARM, param1=1.0)
        self.get_logger().info('Arm command sent')

    def engage_offboard_mode(self):
        self.publish_vehicle_command(
            VehicleCommand.VEHICLE_CMD_DO_SET_MODE, param1=1.0, param2=6.0)
        self.get_logger().info('Offboard mode command sent')

    def detect_red_objects_in_camera(self):
        """Use camera feed to detect red objects (people)."""
        if self.latest_frame is None:
            return

        frame = self.latest_frame
        hsv = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)

        # Red color range (two bands in HSV)
        lower_red1 = np.array([0, 100, 100])
        upper_red1 = np.array([10, 255, 255])
        lower_red2 = np.array([170, 100, 100])
        upper_red2 = np.array([180, 255, 255])

        mask1 = cv2.inRange(hsv, lower_red1, upper_red1)
        mask2 = cv2.inRange(hsv, lower_red2, upper_red2)
        mask = mask1 | mask2

        red_pixels = cv2.countNonZero(mask)

        if red_pixels > 500:
            cx, cy = self.get_red_centroid(mask)
            self.get_logger().info(
                f'*** CAMERA: RED OBJECT DETECTED ({red_pixels} px) at screen ({cx}, {cy}) ***')

            # Also check if we are close to a known person
            for i, (px, py) in enumerate(self.people_positions):
                if i in self.detected_people:
                    continue
                distance = math.sqrt(
                    (self.current_position[0] - px) ** 2 +
                    (self.current_position[1] - py) ** 2
                )
                if distance < self.detection_radius:
                    self.detected_people.add(i)
                    self.get_logger().info(
                        f'*** Person {i+1} CONFIRMED at ({px}, {py}) ***')

    def get_red_centroid(self, mask):
        M = cv2.moments(mask)
        if M['m00'] == 0:
            return (0, 0)
        return (int(M['m10'] / M['m00']), int(M['m01'] / M['m00']))

    def timer_callback(self):
        self.publish_offboard_control_mode()
        self.publish_trajectory_setpoint()

        if self.offboard_setpoint_counter == 10:
            self.engage_offboard_mode()
            self.arm()
        if self.offboard_setpoint_counter < 11:
            self.offboard_setpoint_counter += 1

        self.theta += self.angular_speed * 0.1
        if self.theta > 2 * math.pi:
            self.theta -= 2 * math.pi

        self.detect_red_objects_in_camera()


def main(args=None):
    rclpy.init(args=args)
    node = CircularSearch()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
