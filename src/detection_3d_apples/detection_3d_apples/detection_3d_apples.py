import rclpy
from rclpy.node import Node
from rclpy.executors import MultiThreadedExecutor

from sensor_msgs.msg import CompressedImage, RegionOfInterest
from fsm.srv import GetPoint  # service returns only: bool success

from cv_bridge import CvBridge, CvBridgeError
from ultralytics import YOLO

import os
import numpy as np
import cv2
from datetime import datetime
from rclpy.qos import QoSProfile, QoSReliabilityPolicy


class AppleDetectionNode(Node):
    def __init__(self):
        super().__init__('apple_detection_node')
        self.bridge = CvBridge()
        self.last_image = None
        self.image_received = False


        qos_profile = QoSProfile(depth=10)
        qos_profile.reliability = QoSReliabilityPolicy.BEST_EFFORT

        # Subscribe to camera image stream
        self.create_subscription(
            CompressedImage,
            '/camera/color/image_raw/compressed',
            self.listener_callback_rgb,
            qos_profile
        )


        # Publisher for ROI
        self.bbox_pub = self.create_publisher(
            RegionOfInterest,
            '/apple_detection/bbox_coords',
            10
        )

        # Folder for debug snapshots
        self.out_dir = os.path.expanduser('~/apple_detections')
        os.makedirs(self.out_dir, exist_ok=True)

        # Load YOLO model
        model_path = self.declare_parameter(
            'model_path',
            os.path.join(os.path.dirname(__file__), 'weights', 'best.pt')
        ).get_parameter_value().string_value
        self.get_logger().info(f"Loading YOLO model from: {model_path}")
        self.model = YOLO(model_path)

        # Service server
        self.create_service(GetPoint, 'get_point', self.handle_get_point)

    def listener_callback_rgb(self, msg: CompressedImage):
        try:
            np_arr = np.frombuffer(msg.data, np.uint8)
            cv_img = cv2.imdecode(np_arr, cv2.IMREAD_COLOR)
            self.last_image = cv_img

            if not self.image_received:
                self.get_logger().info("Received first camera image.")
                self.image_received = True

        except CvBridgeError as e:
            self.get_logger().error(f"CV Bridge error: {e}")
        except Exception as e:
            self.get_logger().error(f"Image callback error: {e}")

    def handle_get_point(self, request, response):
        self.get_logger().info("Received a service request on 'get_point'")
        if self.last_image is None:
            self.get_logger().warn("No image received.")
            response.success = False
            return response

        cv_img = self.last_image
        results = self.model(cv_img)[0]
        boxes = results.boxes.xyxy.cpu().numpy()
        confs = results.boxes.conf.cpu().numpy()
        clss = results.boxes.cls.cpu().numpy().astype(int)

        best = None
        for (x1, y1, x2, y2), conf, cls in zip(boxes, confs, clss):
            if cls != 0 or conf <= 0.5:
                continue
            x1i, y1i = max(0, int(x1)), max(0, int(y1))
            x2i = min(cv_img.shape[1] - 1, int(x2))
            y2i = min(cv_img.shape[0] - 1, int(y2))
            if x2i <= x1i or y2i <= y1i:
                continue
            roi = cv_img[y1i:y2i, x1i:x2i]
            if roi.size == 0:
                continue
            mb, mg, mr = cv2.mean(roi)[:3]
            if not (mr > mg * 1.2 and mr > mb * 1.2 and mr > 100):
                continue
            if best is None or conf > best[0]:
                best = (conf, x1i, y1i, x2i, y2i)

        if best:
            _, x1i, y1i, x2i, y2i = best
            width = x2i - x1i
            height = y2i - y1i

            roi_msg = RegionOfInterest()
            roi_msg.x_offset = x1i
            roi_msg.y_offset = y1i
            roi_msg.width = width
            roi_msg.height = height

            self.bbox_pub.publish(roi_msg)
            self.get_logger().info(f"Published bbox: x={x1i}, y={y1i}, w={width}, h={height}")

            # Optional: save snapshot
            cv2.rectangle(cv_img, (x1i, y1i), (x2i, y2i), (0, 255, 0), 2)
            filename = os.path.join(
                self.out_dir, f"apple_{datetime.now().strftime('%Y%m%d_%H%M%S')}.jpg"
            )
            cv2.imwrite(filename, cv_img)

            response.success = True
        else:
            self.get_logger().info("No valid apple detected.")
            response.success = False

        return response


def main(args=None):
    rclpy.init(args=args)
    node = AppleDetectionNode()
    executor = MultiThreadedExecutor()
    executor.add_node(node)
    executor.spin()
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
