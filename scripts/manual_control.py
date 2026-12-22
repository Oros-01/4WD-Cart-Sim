"""Ручное управление тележкой в Gazebo с клавиатуры и кнопок."""
import math
from pathlib import Path
import sys

import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from PyQt5 import QtCore, QtWidgets
from rclpy.node import Node
from sensor_msgs.msg import JointState


KEYS = {
    QtCore.Qt.Key_W: "forward", QtCore.Qt.Key_Up: "forward",
    QtCore.Qt.Key_S: "back", QtCore.Qt.Key_Down: "back",
    QtCore.Qt.Key_A: "left", QtCore.Qt.Key_Left: "left",
    QtCore.Qt.Key_D: "right", QtCore.Qt.Key_Right: "right",
}


class CartControl(Node):
    def __init__(self):
        super().__init__("cart_manual_control")
        self.publisher = self.create_publisher(Twist, "/cmd_vel", 10)
        self.create_subscription(Odometry, "/odom", self.on_odom, 1)
        self.create_subscription(JointState, "/joint_states", self.on_joints, 1)
        self.velocity = 0.0
        self.joints = {}

    def on_odom(self, msg):
        self.velocity = msg.twist.twist.linear.x

    def on_joints(self, msg):
        self.joints = dict(zip(msg.name, msg.position))

    def publish(self, speed=0.0, steer=0.0):
        cmd = Twist()
        cmd.linear.x = speed
        # AckermannDrive reverses the steering sign for negative target speed.
        cmd.angular.z = steer if speed >= 0 else -steer
        self.publisher.publish(cmd)
        return cmd


class ControlWindow(QtWidgets.QWidget):
    def __init__(self, node):
        super().__init__()
        self.node = node
        self.keys = set()
        self.buttons = set()
        self.setWindowTitle("Управление тележкой")
        self.setFocusPolicy(QtCore.Qt.StrongFocus)
        self.setMinimumWidth(390)
        self.setWindowFlag(QtCore.Qt.WindowStaysOnTopHint, True)
        layout = QtWidgets.QVBoxLayout(self)
        heading = QtWidgets.QLabel("Управление тележкой")
        heading.setStyleSheet("font-size: 19px; font-weight: 600;")
        layout.addWidget(heading)
        layout.addWidget(QtWidgets.QLabel("Удерживайте кнопки или клавиши WASD / стрелки."))
        grid = QtWidgets.QGridLayout()
        for row, col, label, actions in [
            (0, 0, "↖ Влево", {"forward", "left"}),
            (0, 1, "↑ Вперёд", {"forward"}),
            (0, 2, "Вправо ↗", {"forward", "right"}),
            (1, 0, "← Лево", {"left"}),
            (1, 1, "■ Стоп", set()),
            (1, 2, "Право →", {"right"}),
            (2, 0, "↙ Назад", {"back", "left"}),
            (2, 1, "↓ Назад", {"back"}),
            (2, 2, "Назад ↘", {"back", "right"}),
        ]:
            button = QtWidgets.QPushButton(label)
            button.setFocusPolicy(QtCore.Qt.NoFocus)
            button.setMinimumHeight(44)
            if actions:
                button.pressed.connect(lambda a=actions: self.set_buttons(a))
                button.released.connect(lambda: self.set_buttons(set()))
            else:
                button.pressed.connect(self.stop)
            grid.addWidget(button, row, col)
        layout.addLayout(grid)

        camera = QtWidgets.QComboBox()
        camera.addItems(["Слежение за тележкой", "Передняя подвеска", "Задняя подвеска", "Свободная камера"])
        camera.setFocusPolicy(QtCore.Qt.NoFocus)
        camera.currentIndexChanged.connect(self.set_camera)
        layout.addWidget(camera)
        self.set_camera(0)
        self.gauges = {}
        for axle in ("FL", "FR", "RL", "RR"):
            gauge = QtWidgets.QProgressBar()
            gauge.setRange(-500, 500)
            gauge.setFormat(axle)
            gauge.setAlignment(QtCore.Qt.AlignCenter)
            layout.addWidget(gauge)
            self.gauges[axle] = gauge

        self.speed = QtWidgets.QSlider(QtCore.Qt.Horizontal)
        self.speed.setRange(2, 15)
        self.speed.setValue(7)
        self.speed.setFocusPolicy(QtCore.Qt.NoFocus)
        self.speed_label = QtWidgets.QLabel()
        self.speed.valueChanged.connect(self.update_speed_label)
        self.update_speed_label()
        layout.addWidget(self.speed_label)
        layout.addWidget(self.speed)
        self.status = QtWidgets.QLabel("Ожидание телеметрии…")
        self.status.setWordWrap(True)
        layout.addWidget(self.status)
        layout.addWidget(QtWidgets.QLabel("Пробел — остановка. Отпустите клавиши для торможения."))
        self.timer = QtCore.QTimer(self)
        self.timer.timeout.connect(self.tick)
        self.timer.start(50)

    def set_camera(self, index):
        Path("/tmp/rover_view_mode").write_text(str(index))

    def update_speed_label(self):
        self.speed_label.setText(f"Заданная скорость: {self.speed.value()/10:.1f} м/с")

    def set_buttons(self, actions):
        self.buttons = set(actions)

    def stop(self):
        self.keys.clear()
        self.buttons.clear()
        self.node.publish()

    def keyPressEvent(self, event):
        if event.key() == QtCore.Qt.Key_Space:
            self.stop()
        elif event.key() in KEYS and not event.isAutoRepeat():
            self.keys.add(event.key())
        else:
            super().keyPressEvent(event)

    def keyReleaseEvent(self, event):
        if event.key() in KEYS and not event.isAutoRepeat():
            self.keys.discard(event.key())
        else:
            super().keyReleaseEvent(event)

    def changeEvent(self, event):
        if event.type() == QtCore.QEvent.ActivationChange and not self.isActiveWindow():
            self.stop()
        super().changeEvent(event)

    def closeEvent(self, event):
        self.stop()
        self.timer.stop()
        super().closeEvent(event)

    def target(self):
        actions = {KEYS[key] for key in self.keys} | self.buttons
        direction = int("forward" in actions) - int("back" in actions)
        turn = int("left" in actions) - int("right" in actions)
        return direction * self.speed.value()/10, turn * 0.4

    def tick(self):
        for _ in range(4):
            rclpy.spin_once(self.node, timeout_sec=0.0)
        speed, steer = self.target()
        self.node.publish(speed, steer)
        joints = self.node.joints
        for axle, gauge in self.gauges.items():
            mm = 1000*joints.get("susp_"+axle, 0)
            gauge.setValue(round(mm*10))
            gauge.setFormat(f"{axle}   {mm:+.1f} мм")
        steering = " | ".join(f"{name[-2:]} {math.degrees(joints.get(name, 0)):+.1f}°"
                              for name in ("steer_FL", "steer_FR"))
        suspension = "  ".join(f"{name[-2:]} {1000*joints.get(name, 0):+.1f}"
                              for name in ("susp_FL", "susp_FR", "susp_RL", "susp_RR"))
        self.status.setText(f"Скорость {self.node.velocity:+.2f} м/с  ·  Руление {steering}\n"
                            f"Ход подвески, мм: {suspension}")


def main():
    rclpy.init()
    app = QtWidgets.QApplication(sys.argv)
    node = CartControl()
    window = ControlWindow(node)
    window.adjustSize()
    area = app.primaryScreen().availableGeometry()
    window.move(area.right()-window.width()-20, area.top()+60)
    window.show()
    try:
        app.exec_()
    finally:
        node.publish()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
