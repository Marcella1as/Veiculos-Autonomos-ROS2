# -*- coding: utf-8 -*-
import serial
import numpy as np
import time
import rclpy 
from rclpy.node import Node
from std_msgs.msg import Float32

DEVICE = '/dev/ttyUSB0'
BAUDRATE = 57600

REDUCAO_EIXO = 7.8
RAIO_RODA = 0.08
MEAN_FILTER = 4

class EncoderNode(Node):
    def __init__(self):
        super().__init__('encoder_node')
        self.publisher_ = self.create_publisher(Float32, '/car/encoder_vel', 10)
        self.timer = self.create_timer(0.1, self.timer_callback)

        try:
            self.ser = serial.Serial(DEVICE, BAUDRATE, timeout=1)
            self.get_logger().info(f'Conectado ao encoder em {DEVICE} @ {BAUDRATE}')
        except Exception as e:
            self.get_logger().error(f'Erro ao abrir serial: {e}')
            self.ser = None


        self.vel = 0.0
        self.vant = [0.0] * MEAN_FILTER

    def filter(self, v):
        """Filtro da média móvel"""
        self.vant = self.vant[:-1]
        self.vant.insert(0, v)
        return sum(self.vant) / MEAN_FILTER

    def getVel(self):
        """Lê velocidade em m/s a partir do RPM do motor"""
        if self.ser is None:
            return 0.0

        try:
            self.ser.flushInput()
            rpm = float(self.ser.readline().decode('utf-8').strip())
            rpm = rpm / REDUCAO_EIXO
            vel = RAIO_RODA * (np.pi / 30.0) * rpm
            if not np.isnan(vel):
                self.vel = vel
            self.vel = self.filter(self.vel)
        except Exception as e:
            self.get_logger().warn(f'Falha ao ler encoder: {e}')
        return self.vel

    def timer_callback(self):
        """Publica velocidade a cada ciclo"""
        vel = self.getVel()
        msg = Float32()
        msg.data = float(vel)
        self.publisher_.publish(msg)
        self.get_logger().info(f'Encoder -> {vel:.2f} m/s')

    def destroy_node(self):
        if self.ser:
            self.ser.close()
        super().destroy_node()

def main(args=None):
    rclpy.init(args=args)
    node = EncoderNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
