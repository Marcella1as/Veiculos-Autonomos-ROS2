# -*- coding: utf-8 -*-
import time
import numpy as np
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from std_msgs.msg import Float32
from adafruit_servokit import ServoKit

# canais do PCA9685
SERVO_STEERING = 0
SERVO_THROTTLE = 1
SERVO_PAN      = 4
SERVO_TILT     = 5

MAX_STERRING_ANGLE  = 20.0
ZERO_STERRING_ANGLE = 100.0
GAIN_STERRING_ANGLE = 50.0 / MAX_STERRING_ANGLE

ZERO_THROTTLE_ANGLE = 95.0

class ServosNode(Node):
    def __init__(self):
        super().__init__('servos_node')

        self.kit = ServoKit(channels=16)
        self.get_logger().info(" ServoKit inicializado.")

        # subscreve ao tópico de velocidade/esterçamento
        # geometry_msgs/Twist:
        #  - linear.x = velocidade (rad)
        #  - angular.z = esterçamento (rad)
        self.create_subscription(Twist, '/car/cmd_vel', self.cmd_vel_callback, 10)

        # subscreve comandos da câmera
        self.create_subscription(Float32, '/camera/cmd_pan', self.cmd_pan_callback, 10)
        self.create_subscription(Float32, '/camera/cmd_tilt', self.cmd_tilt_callback, 10)

     
        self.trim_steer = 0.0
        self.trim_throttle = 0.0
        self.trim_pan = 0.0
        self.trim_tilt = 0.0

    # comando do carro
    def cmd_vel_callback(self, msg: Twist):
        """Recebe velocidade linear (linear.x) e esterçamento (angular.z)."""
        v = msg.linear.x  
        st = msg.angular.z 
        self.setU(v)
        self.setSteer(st)

    def setU(self, u):
        """Torque/velocidade do motor"""
        u = np.rad2deg(u + self.trim_throttle)
        u = np.clip(u, -90.0, 90.0)
        u += 90.0
        u = np.clip(u, 0.0, 180.0)
        self.kit.servo[SERVO_THROTTLE].angle = u

    def setSteer(self, st):
        """Esterçamento"""
        st = np.rad2deg(st + self.trim_steer)
        st = np.clip(st, -MAX_STERRING_ANGLE, MAX_STERRING_ANGLE)
        st = GAIN_STERRING_ANGLE * st + ZERO_STERRING_ANGLE
        st = np.clip(st, 0.0, 180.0)
        self.kit.servo[SERVO_STEERING].angle = st

    # comando de camera
    def cmd_pan_callback(self, msg: Float32):
        self.setPan(msg.data)

    def cmd_tilt_callback(self, msg: Float32):
        self.setTilt(msg.data)

    def setPan(self, ang):
        ang = np.rad2deg(ang + self.trim_pan)
        ang += 90.0
        ang = np.clip(ang, 0.0, 180.0)
        self.kit.servo[SERVO_PAN].angle = ang

    def setTilt(self, ang):
        ang = np.rad2deg(ang + self.trim_tilt)
        ang = np.clip(ang, -50.0, 50.0)
        ang += 90.0
        ang = np.clip(ang, 0.0, 180.0)
        self.kit.servo[SERVO_TILT].angle = ang

    def destroy_node(self):
        self.get_logger().info("Desligando servos.")
        self.kit.servo[SERVO_STEERING].angle = None
        self.kit.servo[SERVO_THROTTLE].angle = None
        self.kit.servo[SERVO_PAN].angle = None
        self.kit.servo[SERVO_TILT].angle = None
        super().destroy_node()

def main(args=None):
    rclpy.init(args=args)
    node = ServosNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
