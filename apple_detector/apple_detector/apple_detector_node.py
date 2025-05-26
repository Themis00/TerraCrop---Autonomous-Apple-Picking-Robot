import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from cv_bridge import CvBridge
import cv2
import os

class AppleDetectorNode(Node):
    def __init__(self):
        super().__init__('apple_detector')
        self.subscription = self.create_subscription(
            Image,
            '/camera/color/image_raw',
            self.listener_callback,
            10)
        self.bridge = CvBridge()
        self.frame_count = 0  # Tel het aantal frames dat is ontvangen

    def listener_callback(self, msg):
        # Converteer de ROS image naar OpenCV formaat
        frame = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
        
        # Verhoog de frame teller
        self.frame_count += 1
        
        # Sla de afbeelding op als een jpg-bestand met een uniek naam
        filename = f"frame_{self.frame_count}.jpg"
        cv2.imwrite(filename, frame)
        
        # Toon het beeld in een OpenCV venster
        cv2.imshow("Camera Image", frame)
        cv2.waitKey(1)
        
        self.get_logger().info(f"Image {filename} saved.")

def main(args=None):
    rclpy.init(args=args)
    node = AppleDetectorNode()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()
