#!/usr/bin/env python3

# Import necessary ROS 2 and Python libraries
import rclpy
from rclpy.node import Node
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.qos import QoSPresetProfiles

from sensor_msgs.msg import Image, CompressedImage, RegionOfInterest
from fsm.srv import GetPoint

from cv_bridge import CvBridge
from ultralytics import YOLO

import numpy as np
import os
import cv2
import time
from datetime import datetime


class AppleDetectionNode(Node):
    """
    ROS 2 node that uses a YOLO model to detect apples in camera images.
    It responds to a service call by capturing one image frame, running YOLO,
    detecting apples, and publishing the Region of Interest (ROI) of the best detection.
    """
    def __init__(self):
        super().__init__('apple_detection_node')

        # Bridge for converting between ROS Image messages and OpenCV images
        self.bridge = CvBridge()

        # Read the 'image_transport' parameter from the parameter server
        # Options: 'raw' or 'compressed'; default is 'raw'
        transport = self.declare_parameter("image_transport", "raw").get_parameter_value().string_value
        self.use_compressed = (transport == "compressed")
        self.get_logger().info(
            f"Using image_transport = '{transport}'. "
            f"Will subscribe to {'compressed' if self.use_compressed else 'raw'} topic when requested."
        )

        # Use a built-in sensor data QoS preset that matches typical camera publishers
        self.sensor_qos = QoSPresetProfiles.SENSOR_DATA.value

        # Publisher for sending the bounding box coordinates (as a RegionOfInterest message)
        self.bbox_pub = self.create_publisher(
            RegionOfInterest,
            '/apple_detection/bbox_coords',
            10
        )

        # Create output directory for saving snapshots (for both detections and misses)
        self.out_dir = os.path.expanduser('~/apple_detections')
        os.makedirs(self.out_dir, exist_ok=True)

        # Load YOLO model for apple detection (model path provided via ROS parameter)
        model_path = self.declare_parameter(
            'model_path',
            os.path.join(os.path.dirname(__file__), 'weights', 'best.pt')
        ).get_parameter_value().string_value
        self.get_logger().info(f"Loading YOLO model from: {model_path}")
        self.model = YOLO(model_path)

        # Placeholder for storing the received image message
        self.latest_image_msg = None
        self.image_received = False  # Flag to know when an image has arrived

        # Create a ReentrantCallbackGroup to allow callbacks to run in parallel threads
        self.cb_group = ReentrantCallbackGroup()

        # Declare the 'get_point' service, using the same callback group
        self.create_service(
            GetPoint,
            'get_point',
            self.handle_get_point,
            callback_group=self.cb_group
        )


    def _compressed_callback(self, msg: CompressedImage):
        """
        One-shot callback for receiving a compressed image.
        Stores the message and sets the image_received flag.
        """
        if not self.image_received:
            self.get_logger().info("CompressedImage callback triggered (one-shot).")
            self.latest_image_msg = msg
            self.image_received = True


    def _raw_callback(self, msg: Image):
        """
        One-shot callback for receiving a raw image.
        Stores the message and sets the image_received flag.
        """
        if not self.image_received:
            self.get_logger().info("Raw Image callback triggered (one-shot).")
            self.latest_image_msg = msg
            self.image_received = True


    def handle_get_point(self, request, response):
        """
        Service callback that waits for one image frame and processes it:
        - Creates a temporary one-time image subscription
        - Waits (max 5 seconds) for image reception
        - If received, runs YOLO to detect apples
        - Publishes the ROI of the best apple (if any)
        - Saves an image snapshot and sets response.success accordingly
        """
        # Reset state before subscribing
        self.latest_image_msg = None
        self.image_received = False

        # Set appropriate topic and callback based on transport type
        if self.use_compressed:
            topic = '/camera/color/image_raw/compressed'
            callback_fn = self._compressed_callback
            msg_type = CompressedImage
            self.get_logger().info("Service call received: subscribing to compressed topic.")
        else:
            topic = '/camera/color/image_raw'
            callback_fn = self._raw_callback
            msg_type = Image
            self.get_logger().info("Service call received: subscribing to raw topic.")

        # Create a temporary subscription to receive a single image
        sub = self.create_subscription(
            msg_type,
            topic,
            callback_fn,
            self.sensor_qos,
            callback_group=self.cb_group
        )
        self.get_logger().info(
            f"One-shot subscription to '{topic}' created. Waiting up to 5 seconds for a frame..."
        )

        # Wait (max 50 seconds) for image to arrive (in parallel via ReentrantCallbackGroup)
        timeout_sec = 50.0  
        start_time = time.time()
        while rclpy.ok() and not self.image_received and (time.time() - start_time) < timeout_sec:
            time.sleep(0.05)  # Short sleep to allow other threads to run

        # Destroy the temporary one-shot subscription after timeout or image arrival
        self.destroy_subscription(sub)
        self.get_logger().info("One-shot subscription destroyed.")

        # If no image was received, return failure
        if not self.image_received or self.latest_image_msg is None:
            self.get_logger().warn("No image received within 50 seconds. Returning success=False.")
            response.success = False
            return response

        # Try converting the received image to OpenCV format
        try:
            if self.use_compressed:
                np_arr = np.frombuffer(self.latest_image_msg.data, np.uint8)
                cv_img = cv2.imdecode(np_arr, cv2.IMREAD_COLOR)
            else:
                cv_img = self.bridge.imgmsg_to_cv2(self.latest_image_msg, desired_encoding='bgr8')
        except Exception as e:
            self.get_logger().error(f"Failed to decode incoming image: {e}")
            response.success = False
            return response

        # Run YOLO detection on the image
        img_copy = cv_img.copy()
        results = self.model(img_copy)[0]  # Run inference and take the first result
        boxes = results.boxes.xyxy.cpu().numpy()  # Bounding box coordinates
        confs = results.boxes.conf.cpu().numpy()  # Confidence scores
        clss = results.boxes.cls.cpu().numpy().astype(int)  # Class indices

        best = None  # Placeholder for best detection
        for (x1, y1, x2, y2), conf, cls in zip(boxes, confs, clss):
            # Only consider class 0 (apple), with confidence > 0.5
            if cls != 0 or conf <= 0.5:
                continue

            # Clamp bounding box coordinates to image size
            x1i, y1i = max(0, int(x1)), max(0, int(y1))
            x2i = min(img_copy.shape[1] - 1, int(x2))
            y2i = min(img_copy.shape[0] - 1, int(y2))
            if x2i <= x1i or y2i <= y1i:
                continue

            roi = img_copy[y1i:y2i, x1i:x2i]
            if roi.size == 0:
                continue

            # Compute average color of the ROI
            mb, mg, mr = cv2.mean(roi)[:3]
            self.get_logger().info(f"Red={mr:.1f}, Green={mg:.1f}, Blue={mb:.1f}")

            # Apply a simple color filter for red dominance (apple-like)
            if not (mr > mg * 1.05 and mr > mb * 1.05 and mr > 60):
                continue

            # Track the best (highest confidence) apple candidate
            if best is None or conf > best[0]:
                best = (conf, x1i, y1i, x2i, y2i)

        # If a valid detection was found, publish ROI and mark snapshot
        if best:
            _, x1i, y1i, x2i, y2i = best
            width = x2i - x1i
            height = y2i - y1i

            # Create and publish a RegionOfInterest message
            roi_msg = RegionOfInterest()
            roi_msg.x_offset = x1i
            roi_msg.y_offset = y1i
            roi_msg.width = width
            roi_msg.height = height

            self.bbox_pub.publish(roi_msg)
            self.get_logger().info(
                f"Published bbox: x={x1i}, y={y1i}, w={width}, h={height}"
            )

            # Draw rectangle on image for saved snapshot
            cv2.rectangle(img_copy, (x1i, y1i), (x2i, y2i), (0, 255, 0), 2)
            snapshot_label = "detected"
            response.success = True
        else:
            # No valid detection found
            self.get_logger().info("No valid apple detected in that frame.")
            snapshot_label = "no_apple"
            response.success = False

        # Save snapshot with timestamp and label (detection vs no detection)
        filename = os.path.join(
            self.out_dir,
            f"{snapshot_label}_{datetime.now().strftime('%Y%m%d_%H%M%S')}.jpg"
        )
        cv2.imwrite(filename, img_copy)
        self.get_logger().info(f"Saved snapshot: {filename}")

        return response


def main(args=None):
    # Initialize ROS 2 node
    rclpy.init(args=args)
    node = AppleDetectionNode()

    # Use MultiThreadedExecutor to allow callbacks in ReentrantCallbackGroup to run in parallel
    executor = MultiThreadedExecutor()
    executor.add_node(node)
    executor.spin()

    # Cleanup on shutdown
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
