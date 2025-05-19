import rclpy
from rclpy.node import Node
from sensor_msgs.msg import CompressedImage
import numpy as np
import cv2

class RedDetectorNode(Node):
    def __init__(self):
        super().__init__('red_detector_node')
        self.subscription = self.create_subscription(
            CompressedImage,
            '/gripper_camera/image_raw/compressed',
            self.image_callback,
            10
        )

    def image_callback(self, msg):
        np_arr = np.frombuffer(msg.data, np.uint8)
        image = cv2.imdecode(np_arr, cv2.IMREAD_COLOR)

        if image is None:
            self.get_logger().warn("Kon afbeelding niet decoderen.")
            return

        # Converteer naar HSV voor betere kleurdetectie
        hsv = cv2.cvtColor(image, cv2.COLOR_BGR2HSV)

        # Definieer HSV-ranges voor rood (twee gebieden in HSV!)
        lower_red1 = np.array([0, 100, 100])
        upper_red1 = np.array([10, 255, 255])
        lower_red2 = np.array([160, 100, 100])
        upper_red2 = np.array([180, 255, 255])

        # Combineer beide rood-maskers
        mask1 = cv2.inRange(hsv, lower_red1, upper_red1)
        mask2 = cv2.inRange(hsv, lower_red2, upper_red2)
        red_mask = cv2.bitwise_or(mask1, mask2)

        # Vind de niet-lege (rood gevonden) coördinaten
        red_pixels = cv2.findNonZero(red_mask)

        if red_pixels is None:
            self.get_logger().info("Geen rood gevonden.")
            return

        # Bereken gemiddelde locatie van rode pixels
        avg = np.mean(red_pixels, axis=0)[0]
        x, y = int(avg[0]), int(avg[1])
        h, w = red_mask.shape

        # Bepaal locatie (tekst)
        hor = "links" if x < w / 3 else "midden" if x < 2 * w / 3 else "rechts"
        ver = "boven" if y < h / 3 else "midden" if y < 2 * h / 3 else "onder"

        self.get_logger().info(f"Rood gevonden: {hor}-{ver} (x={x}, y={y})")

def main(args=None):
    rclpy.init(args=args)
    node = RedDetectorNode()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()
