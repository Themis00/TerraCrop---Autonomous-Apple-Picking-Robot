import rclpy
from rclpy.node import Node
from std_msgs.msg import Bool, String, Int32
from sensor_msgs.msg import CompressedImage
from sensor_msgs.msg import BatteryState

from PyQt5 import QtWidgets, uic, QtGui
from PyQt5.QtCore import QTimer
import sys
import os
import cv2
import numpy as np
from ament_index_python.packages import get_package_share_directory
from rclpy.qos import QoSProfile, QoSReliabilityPolicy, QoSDurabilityPolicy

class ROSNode(Node):
    def __init__(self, main_app):
        super().__init__('gui_node')

        self.main_app = main_app
        
        self.publisher = self.create_publisher(Bool, '/start_robot', 10)
        
        qos_profile = QoSProfile(depth=10)
        qos_profile.reliability = QoSReliabilityPolicy.BEST_EFFORT

        self.subscription = self.create_subscription(
            CompressedImage,
            '/camera/color/image_raw/compressed',
            self.camera_callback,
            qos_profile
        )
        self.get_logger().info("Subscription to /camera/color/image_raw/compressed created")
        self.latest_image = None


        self.battery_subscription = self.create_subscription(
            BatteryState,
            '/io/power/power_watcher',
            self.battery_callback,
            10
        )

        self.apples_sub = self.create_subscription(
            Int32,
            '/picked_apples_count',
            self.apples_callback,
            10
        )

        self.status_sub = self.create_subscription(
            String,
            '/robot_status',
            self.status_callback,
            10
        )


    def camera_callback(self, msg):
        print("Callback triggered")
        np_arr = np.frombuffer(msg.data, np.uint8)
        image = cv2.imdecode(np_arr, cv2.IMREAD_COLOR)
        if image is not None:
            self.get_logger().info(f"Received image: {image.shape}")
        else:
            self.get_logger().warn("Failed to decode image.")
        self.latest_image = image

    def battery_callback(self, msg):
        if msg.percentage is not None:
            percentage = msg.percentage * 100
            battery_message = f"Battery: {percentage:.2f}%"
            self.main_app.update_status_item("Battery", battery_message)
        else:
            self.main_app.update_status_item("Battery", "Battery: No information") 

    def apples_callback(self, msg):
        if msg.data is not None:
            apple_text = f"Picked Apples: {msg.data}"
            self.main_app.update_status_item("Picked Apples", apple_text)
        else:
            self.main_app.update_status_item("Picked Apples", "Picked Apples: No information")

    def status_callback(self, msg):
        if msg.data is not None:
            status_text = f"Robot status: {msg.data}"
            self.main_app.update_status_item("Status", status_text)
        else:
            self.main_app.update_status_item("Status", "Status: No information")           



class MainApp:
    def __init__(self):
        rclpy.init()
        self.node = ROSNode(self)

        self.app = QtWidgets.QApplication(sys.argv)

        ui_path_main = os.path.join(get_package_share_directory('task_gui'), 'ui', 'main_window.ui')
        self.main_window = uic.loadUi(ui_path_main)

        ui_path_camera = os.path.join(get_package_share_directory('task_gui'), 'ui', 'camera_window.ui')
        self.camera_window = uic.loadUi(ui_path_camera)

        self.main_window.startButton.clicked.connect(self.start_operation)
        self.camera_window.stopButton.clicked.connect(self.stop_operation)

        self.ros_timer = QTimer()
        self.ros_timer.timeout.connect(lambda: rclpy.spin_once(self.node, timeout_sec=0))
        self.ros_timer.start(10)

        self.video_timer = QTimer()
        self.video_timer.timeout.connect(self.update_video)
        self.video_timer.start(100)

        self.update_status_item("Battery", "Battery: No information") 
        self.update_status_item("Picked Apples", "Picked Apples: No information")
        self.update_status_item("Status", "Status: No information")  

        self.main_window.show()
        self.app.exec_()

        rclpy.shutdown()

    def ui_path(self, filename):
        return os.path.join(os.path.dirname(__file__), 'ui', filename)

    def start_operation(self):
        self.node.publisher.publish(Bool(data=True))
        self.main_window.hide()
        self.camera_window.show()

    def stop_operation(self):
        self.node.publisher.publish(Bool(data=False))
        self.camera_window.hide()
        self.main_window.show()

    def update_video(self):
        if self.node.latest_image is not None:
            frame = cv2.cvtColor(self.node.latest_image, cv2.COLOR_BGR2RGB)
            h, w, ch = frame.shape
            bytes_per_line = ch * w
            qt_image = QtGui.QImage(frame.data, w, h, bytes_per_line, QtGui.QImage.Format_RGB888)
            pixmap = QtGui.QPixmap.fromImage(qt_image)
            self.camera_window.videoLabel.setPixmap(pixmap)

    def update_status_item(self, label, text):
        list_widget = self.camera_window.statusListWidget
        items = [list_widget.item(i).text() for i in range(list_widget.count())]
        found = False
        for i, item_text in enumerate(items):
            if item_text.startswith(label + ":"):
                list_widget.item(i).setText(text)
                found = True
                break
        if not found:
            list_widget.addItem(text)


def main():
    MainApp()

if __name__ == '__main__':
    main()
