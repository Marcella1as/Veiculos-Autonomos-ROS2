# -*- coding: utf-8 -*-
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from geometry_msgs.msg import Vector3
from cv_bridge import CvBridge

import cv2
import numpy as np
from picamera2 import Picamera2

RESOLUTION = (1296, 972)  # resolução da câmera
FORMAT = 'XRGB8888'

class CameraNode(Node):
    def __init__(self):
        super().__init__('camera_node')
        self.cam = Picamera2()
        self.cam.configure(self.cam.create_preview_configuration(
            main={"format": FORMAT, "size": RESOLUTION}))
        self.cam.start()
        self.get_logger().info("📷 PiCamera2 inicializada.")

        # publishers
        self.pub_img = self.create_publisher(Image, '/camera/image_raw', 10)
        self.pub_ref = self.create_publisher(Vector3, '/camera/ref', 10)

        self.bridge = CvBridge()

        self.timer = self.create_timer(0.1, self.timer_callback)

        self.yaw = 0.0
        self.cx = 0

    def timer_callback(self):
        """Captura frame, publica imagem e referência"""
        frame = self.getImage()

        # publica imagem em ROS
        img_msg = self.bridge.cv2_to_imgmsg(frame, encoding='bgr8')
        self.pub_img.publish(img_msg)

        cx, yaw = self.getRef(frame)

        ref_msg = Vector3()
        ref_msg.x = float(cx)
        ref_msg.y = float(yaw)
        ref_msg.z = 0.0
        self.pub_ref.publish(ref_msg)

        self.get_logger().info(f"Imagem publicada, ref: cx={cx}, yaw={yaw:.2f}")

    # métodos auxiliares
    def getImage(self, gray=False):
        img = self.cam.capture_array()
        if gray:
            img = cv2.cvtColor(img, cv2.COLOR_BGR2GRAY)
        return img

    def getRef(self, frame):
        """Processa imagem para calcular yaw e centro (cx)"""
        lower_black = np.array([0, 0, 0])
        upper_black = np.array([255, 100, 50])

        W, H = frame.shape[1], frame.shape[0]

        frame_blur = cv2.GaussianBlur(frame, (7,7), 0)
        hsv = cv2.cvtColor(frame_blur, cv2.COLOR_BGR2HSV)
        mask = cv2.inRange(hsv, lower_black, upper_black)
        kernel = np.ones((7, 7), np.uint8)
        mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, kernel, iterations=1)

        contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)

        if len(contours) > 0:
            largest_contour = max(contours, key=cv2.contourArea)
            try:
                ALFA, BETA = 0.9, 0.9
                ellipse = cv2.fitEllipse(largest_contour)
                yaw_m = ellipse[2] - 90.0
                if 0.0 < yaw_m < 180.0:
                    yaw_m -= 180.0
                self.yaw = ALFA*self.yaw + (1.0-ALFA)*yaw_m
                self.cx = int(BETA*self.cx + (1.0-BETA)*ellipse[0][0])
                self.cx = np.clip(self.cx, 0, W)
            except:
                pass

        return self.cx, self.yaw

    def destroy_node(self):
        self.get_logger().info("⏹ Encerrando camera_node")
        self.cam.close()
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = CameraNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
