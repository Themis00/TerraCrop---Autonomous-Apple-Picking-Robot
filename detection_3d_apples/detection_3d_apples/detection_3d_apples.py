import rclpy
from rclpy.node import Node
from sensor_msgs.msg import CompressedImage, RegionOfInterest
from cv_bridge import CvBridge, CvBridgeError
from ultralytics import YOLO
import os
import numpy as np
import cv2
from datetime import datetime

# ros2 run detection_3d_apples detection_node 

class AppleDetectionNode(Node):
    def __init__(self):
        super().__init__('apple_detection_node')
        self.bridge = CvBridge()

        # 1) subscription to compressed RGB frames
        self.create_subscription(
            CompressedImage,
            '/camera/color/image_raw/compressed',
            self.listener_callback_rgb,
            10
        )

        # 2) publisher for just the ROI coords
        self.bbox_pub = self.create_publisher(
            RegionOfInterest,
            '/apple_detection/bbox_coords',
            10
        )

        # 3) (opt) output folder for debug snapshots
        self.out_dir = os.path.expanduser('~/apple_detections')
        os.makedirs(self.out_dir, exist_ok=True)

        # 4) load YOLO model
        model_path = self.declare_parameter(
            'model_path',
            os.path.join(os.path.dirname(__file__), 'weights', 'best.pt')
        ).get_parameter_value().string_value
        self.get_logger().info(f"Loading YOLO model from: {model_path}")
        self.model = YOLO(model_path)

    def listener_callback_rgb(self, msg: CompressedImage):
        try:
            # Decode compressed image to OpenCV
            np_arr = np.frombuffer(msg.data, np.uint8)
            cv_img = cv2.imdecode(np_arr, cv2.IMREAD_COLOR)

            # Run YOLO inference
            results = self.model(cv_img)[0]
            boxes = results.boxes.xyxy.cpu().numpy()
            confs = results.boxes.conf.cpu().numpy()
            clss = results.boxes.cls.cpu().numpy().astype(int)

            # Find best apple detection (class 0) above confidence threshold
            best = None
            for (x1, y1, x2, y2), conf, cls in zip(boxes, confs, clss):
                if cls != 0 or conf <= 0.5:
                    continue
                x1i, y1i = max(0,int(x1)), max(0,int(y1))
                x2i = min(cv_img.shape[1]-1,int(x2))
                y2i = min(cv_img.shape[0]-1,int(y2))
                if x2i <= x1i or y2i <= y1i:
                    continue

                # Simple red filter to confirm apple-like color
                roi = cv_img[y1i:y2i, x1i:x2i]
                if roi.size == 0:
                    continue
                mb, mg, mr = cv2.mean(roi)[:3]
                if not (mr > mg*1.2 and mr > mb*1.2 and mr > 100):
                    continue

                # Keep the highest-confidence box
                if best is None or conf > best[0]:
                    best = (conf, x1i, y1i, x2i, y2i)
            # If we found a valid detection, publish just the ROI coords
            if best:
                _, x1i, y1i, x2i, y2i = best
                width  = x2i - x1i
                height = y2i - y1i

                roi_msg = RegionOfInterest()
                roi_msg.x_offset = x1i
                roi_msg.y_offset = y1i
                roi_msg.width    = width
                roi_msg.height   = height

                self.bbox_pub.publish(roi_msg)
                self.get_logger().info(
                    f"Published bbox coords: x={x1i}, y={y1i}, w={width}, h={height}"
                )

                # Optional: draw & save snapshot for debugging
                cv2.rectangle(cv_img, (x1i, y1i), (x2i, y2i), (0,255,0), 2)
                cv2.putText(cv_img, f"{best[0]:.2f}",
                            (x1i, max(0, y1i-10)),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0,255,0), 2)
                filename = os.path.join(
                    self.out_dir,
                    f"apple_{datetime.now().strftime('%Y%m%d_%H%M%S')}.jpg"
                )
                cv2.imwrite(filename, cv_img)
                self.get_logger().info(f"Snapshot saved: {filename}")

        except CvBridgeError as e:
            self.get_logger().error(f"CV Bridge error: {e}")
        except Exception as e:
            self.get_logger().error(f"Detection error: {e}")

def main(args=None):
    rclpy.init(args=args)
    node = AppleDetectionNode()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
