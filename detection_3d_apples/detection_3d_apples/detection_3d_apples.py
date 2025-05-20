import rclpy
from rclpy.node import Node
from sensor_msgs.msg import CompressedImage
from std_srvs.srv import Trigger                                # ①
from std_msgs.msg import Int32                                   # ②
from cv_bridge import CvBridge, CvBridgeError
from ultralytics import YOLO
import os
import numpy as np
import cv2
from datetime import datetime

class AppleDetectionNode(Node):
    def __init__(self):
        super().__init__('apple_detection_node')
        self.bridge = CvBridge()

        # 1) We slaan voortaan alleen het laatste frame op
        self.latest_msg: CompressedImage = None
        self.create_subscription(
            CompressedImage,
            '/camera/color/image_raw/compressed',
            self._rgb_cb,                                         # ★ gewijzigd
            10
        )

        # 2) Publisher voor het resultaat (aantal appels)
        self.result_pub = self.create_publisher(Int32, '/apple_detection/result', 10)  # ★ nieuw

        # 3) Service waarmee we op commando detecteren
        self.create_service(Trigger, 'detect_apples_once', self._handle_detect_once)   # ★ nieuw

        # Directory om geannoteerde foto's te saven
        self.out_dir = os.path.expanduser('~/apple_detections')
        os.makedirs(self.out_dir, exist_ok=True)

        self.get_logger().info("Node gestart: apple_detection_node (one-shot service)")

        # Laad je YOLO-model
        model_path = self.declare_parameter(
            'model_path',
            os.path.join(os.path.dirname(__file__), 'weights', 'best.pt')
        ).get_parameter_value().string_value
        self.get_logger().info(f"Loading YOLO model from: {model_path}")
        self.model = YOLO(model_path)

    def _rgb_cb(self, msg: CompressedImage):
        # ★ alleen opslaan, geen detectie meer hier
        self.latest_msg = msg

    def _handle_detect_once(self, request, response):
        # ★ service handler: voert wél detectie uit, maar slechts één keer per call
        if self.latest_msg is None:
            response.success = False
            response.message = "Nog geen frame ontvangen"
            return response

        # Decodeer het opgeslagen frame
        np_arr = np.frombuffer(self.latest_msg.data, np.uint8)
        cv_img = cv2.imdecode(np_arr, cv2.IMREAD_COLOR)

        # YOLO-detectie
        results = self.model(cv_img)[0]
        boxes = results.boxes.xyxy.cpu().numpy()
        confs = results.boxes.conf.cpu().numpy()
        clss = results.boxes.cls.cpu().numpy().astype(int)

        # Vind hoogste-confidence geldige detectie
        candidates = []
        for (x1, y1, x2, y2), conf, cls in zip(boxes, confs, clss):
            if cls != 0 or conf <= 0.5:
                continue
            # omzetten naar ints binnen beeld
            x1i, y1i = max(0,int(x1)), max(0,int(y1))
            x2i = min(cv_img.shape[1]-1,int(x2))
            y2i = min(cv_img.shape[0]-1,int(y2))
            if x2i <= x1i or y2i <= y1i:
                continue
            # kleurfilter (rood)
            roi = cv_img[y1i:y2i, x1i:x2i]
            if roi.size == 0:
                continue
            mb, mg, mr = cv2.mean(roi)[:3]
            if not (mr > mg*1.2 and mr > mb*1.2 and mr > 100):
                continue
            candidates.append((conf, (x1i, y1i, x2i, y2i)))

        # Als er een detectie is, teken en publiceer
        count = 0
        if candidates:
            best_conf, (x1i, y1i, x2i, y2i) = max(candidates, key=lambda c: c[0])
            count = 1
            # teken bounding box
            cv2.rectangle(cv_img, (x1i, y1i), (x2i, y2i), (0,255,0), 2)
            label = f"appel {best_conf:.2f}"
            cv2.putText(cv_img, label,
                        (x1i, max(0, y1i-10)),
                        cv2.FONT_HERSHEY_SIMPLEX,
                        0.5, (0,255,0), 2)
            # sla op
            filename = os.path.join(
                self.out_dir,
                f"apple_once_{datetime.now().strftime('%Y%m%d_%H%M%S')}.jpg"
            )
            cv2.imwrite(filename, cv_img)
            self.get_logger().info(f"Opgeslagen {filename} met confidence {best_conf:.2f}")

        # publiceer het aantal gevonden appels (0 of 1)
        self.result_pub.publish(Int32(data=count))

        # zet de service-response
        response.success = True
        response.message = f"Gevonden appels: {count}"
        return response

def main(args=None):
    rclpy.init(args=args)
    node = AppleDetectionNode()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
