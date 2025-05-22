import rclpy
from rclpy.node import Node
from std_msgs.msg import String

from PyQt5 import QtWidgets, uic
from PyQt5.QtCore import QTimer
import sys
import os


class StatusGui(Node):
    def __init__(self):
        super().__init__('status_gui_node')

        self.app = QtWidgets.QApplication(sys.argv)

        ui_path = os.path.join(os.path.dirname(__file__), 'ui', 'main_window.ui')
        self.window = uic.loadUi(ui_path)

        self.status_label = self.window.findChild(QtWidgets.QLabel, 'statusLabel')
        if not self.status_label:
            print("⚠️ Could not find QLabel named 'statusLabel' in the UI.")



        self.latest_status = ""

        self.subscription = self.create_subscription(
            String,
            '/status',
            self.status_callback,
            10
        )

        self.timer = QTimer()
        self.timer.timeout.connect(self.update_gui)
        self.timer.start(100) 

        self.ros_spin_timer = QTimer()
        self.ros_spin_timer.timeout.connect(lambda: rclpy.spin_once(self, timeout_sec=0))
        self.ros_spin_timer.start(10)

        self.window.show()
        self.app.exec_()

    def status_callback(self, msg):
        self.latest_status = msg.data
        print(f"[ROS] Got message: {msg.data}")

    def update_gui(self):
        self.status_label.setText(self.latest_status)
        print(f"[GUI] Updated label: {self.latest_status}")


def main(args=None):
    rclpy.init(args=args)
    gui = StatusGui()
    rclpy.shutdown()
