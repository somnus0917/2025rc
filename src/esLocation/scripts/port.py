import serial
import struct
import rospy
from sensor_msgs.msg import Imu
import math
from tf.transformations import euler_from_quaternion, quaternion_from_euler
import time


current_radian = 0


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
            return True
        except Exception as exc:
            print("串口无法打开")
            return False

    def close_port(self):
        if self.ser:
            self.ser.close()
            print(f"串口{self.port}成功关闭")

    def clear_buffer(self):
        while self.ser.in_waiting > 0:
            self.ser.read(self.ser.in_waiting)

    
    def send_data(self, send_data):
        if self.ser and self.ser.is_open:
            #self.ser.reset_input_buffer()
            frame_head = bytes([0x0A])
            frame_tail = bytes([0x0B])
            data_body = b"".join(struct.pack("f", x) for x in send_data)
            full_data = frame_head + data_body + frame_tail
            if self.ser and self.ser.is_open:
                self.ser.write(full_data)
            else:
                print("串口不可用")
            print("发送了:", full_data.hex())


def imu_callback(msg):
    global current_radian
    orientation = msg.orientation
    _, _, yaw = euler_from_quaternion(
        [orientation.x, orientation.y, orientation.z, orientation.w]
    )

    current_radian = yaw


def main():
    rospy.init_node("test_send")
    rospy.Subscriber("/imu", Imu, imu_callback)
    rate = rospy.Rate(2)
    test_data = []
    port = SerialPorter()
    port.open_port()

    while not rospy.is_shutdown():
        test_data = []
        test_data.append(10.78)
        test_data.append(current_radian)
        port.send_data(test_data)
        rate.sleep()


if __name__ == "__main__":
    main()
