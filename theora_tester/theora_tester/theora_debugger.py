import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from cv_bridge import CvBridge
import cv2
import os

class ImageSaver(Node):
    def __init__(self):
        super().__init__('image_saver')
        self.subscription = self.create_subscription(
            Image,
            '/gripper_camera/image_raw',  # <-- GEEN theora
            self.callback,
            10
        )
        self.bridge = CvBridge()
        self.counter = 0
        os.makedirs("saved_images", exist_ok=True)

    def callback(self, msg):
        frame = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
        filename = f"saved_images/frame_{self.counter:04d}.jpg"
        cv2.imwrite(filename, frame)
        self.get_logger().info(f"Afbeelding opgeslagen: {filename}")
        self.counter += 1

def main(args=None):
    print("📸 Beelden worden opgeslagen van /camera/color/image_raw naar ./saved_images/")
    rclpy.init(args=args)
    node = ImageSaver()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
