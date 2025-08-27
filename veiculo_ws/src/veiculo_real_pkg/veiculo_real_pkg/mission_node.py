# -*- coding: utf-8 -*-
import rclpy
from rclpy.node import Node
import numpy as np
import time

from geometry_msgs.msg import Twist
from std_msgs.msg import Float32
from nav_msgs.msg import Odometry
from geometry_msgs.msg import Vector3

CAR = {
    'VELMAX': 5.0,
    'ACCELMAX': 0.5,
    'STEERMAX': np.deg2rad(20.0),
    'MASS': 5.20,
    'L': 0.36,
    'RMOTOR': 10,
    'KVMOTOR': 2100,
    'GRAVITY': 9.78,
}
ALFA = 0.3

class MissionNode(Node):
    def __init__(self):
        super().__init__('mission_node')

        # estados
        self.t = 0.0
        self.dt = 0.1
        self.v = 0.0
        self.v_ant = 0.0
        self.a = 0.0
        self.th = 0.0
        self.w = 0.0
        self.p = np.array([0.0, 0.0])
        self.vref = 0.0
        self.u = 0.0
        self.st = 0.0

        self.pwm = 0.0

        # subscreve sensores
        self.create_subscription(Float32, '/encoder/vel', self.encoder_callback, 10)
        self.create_subscription(Vector3, '/camera/ref', self.camera_callback, 10)

        # publicadores
        self.pub_cmd = self.create_publisher(Twist, '/car/cmd_vel', 10)
        self.pub_state = self.create_publisher(Odometry, '/car/state', 10)

        # Timer
        self.timer = self.create_timer(self.dt, self.step)

        self.get_logger().info("🚙 MissionNode iniciado.")

    # callbacks
    def encoder_callback(self, msg: Float32):
        """Recebe velocidade do encoder"""
        self.v = msg.data

    def camera_callback(self, msg: Vector3):
        """Recebe yaw e centro da câmera"""
        self.cx = msg.x
        self.yaw_cam = msg.y

    # atualização dos estados
    def step(self):
        t0 = self.t
        self.t = float(time.time())

        self.dt = self.t - t0 if t0 > 0 else self.dt

       
        self.a = self.getAccel()
        self.th = self.getYaw()
        self.p = self.getPos()
        self.w = self.v * np.tan(self.st) / CAR['L']

        # controle (exemplo: manter velocidade de 1 m/s)
        self.setVel(1.0)
        self.setSteer(0.0)

        # publica comando
        cmd = Twist()
        cmd.linear.x = float(self.vref)
        cmd.angular.z = float(self.st)
        self.pub_cmd.publish(cmd)

        # publica estados
        odom = Odometry()
        odom.pose.pose.position.x = float(self.p[0])
        odom.pose.pose.position.y = float(self.p[1])
        odom.twist.twist.linear.x = float(self.v)
        odom.twist.twist.angular.z = float(self.w)
        self.pub_state.publish(odom)

    def getPos(self):
        x = self.p[0] + self.v*np.cos(self.th)*self.dt
        y = self.p[1] + self.v*np.sin(self.th)*self.dt
        return np.array((x, y))

    def getYaw(self):
        th = self.th + self.w*self.dt
        if th < 0.0: th += 2*np.pi
        if th > 2*np.pi: th -= 2*np.pi
        return th

    def getAccel(self):
        BETA = 0.05
        a = (self.v - self.v_ant)/self.dt
        self.v_ant = self.v
        return BETA*a + (1.0-BETA)*self.a

    # controle 
    def setVel(self, vref):
        Kp, Kd = 0.7, 0.1
        vref = np.clip(vref, 0.0, CAR['VELMAX'])
        self.vref = ALFA*vref + (1.0-ALFA)*self.vref
        u = Kp*(self.vref - self.v) + Kd*(0.0 - self.u)
        self.u = np.clip(u, -CAR['ACCELMAX'], CAR['ACCELMAX'])

    def setSteer(self, st):
        self.st = np.clip(st, -CAR['STEERMAX'], CAR['STEERMAX'])

def main(args=None):
    rclpy.init(args=args)
    node = MissionNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
