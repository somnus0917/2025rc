import serial
import struct
import rospy
from sensor_msgs.msg import Imu
import math
from tf.transformations import euler_from_quaternion, quaternion_from_euler
import time
current_radian=0

class SerialPorter:
    def __init__(self, port="/dev/ttyUSB0", baudrate=115200, timeout=2):
        self.port = port
        self.baudrate = baudrate
        self.timeout = timeout
        self.ser = None

    def open_port(self):
        try:
            self.ser = serial.Serial(self.port, self.baudrate, timeout=self.timeout)
            self.ser.reset_input_buffer()
            print(f"串口{self.port}成功打开")
        except Exception as exc:
            print("串口无法打开")

    def close_port(self):
        if self.ser:
            self.ser.close()
            print(f"串口{self.port}成功关闭")

    def send_data(self, send_data):
        if self.ser and self.ser.is_open:
            frame_head = bytes([0x0A])
            frame_tail = bytes([0x0B])
            data_body = b"".join(struct.pack("f", x) for x in send_data)
            full_data = frame_head + data_body + frame_tail
            self.ser.write(full_data)
            # print(len(full_data))
            # print("发送了:", full_data.hex())
