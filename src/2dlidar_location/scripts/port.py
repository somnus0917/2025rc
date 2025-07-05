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
            print(len(full_data))
            print("发送了:", full_data.hex())

    def send_data_fast_mode(self, send_data):
        if self.ser and self.ser.is_open:
            frame_head = bytes([0x0C])
            frame_tail = bytes([0x0D])
            data_body = b"".join(struct.pack("f", x) for x in send_data)
            full_data = frame_head + data_body + frame_tail
            self.ser.write(full_data)
            print("fast_send:", full_data.hex())


def normalize_angle(angle):
    """将角度归一化到 [-pi, pi]"""
    return math.atan2(math.sin(angle), math.cos(angle))


def test_send_data(send_data):
    port = SerialPorter("/dev/ttyUSB0")
    port.open_port()
    frame_head = bytes([0x0A])  # 帧头，帧尾
    frame_tail = bytes([0x0B])
    data_body = b"".join(
        struct.pack("f", x) for x in send_data
    )  # 'f' 格式表示浮动点数   一个浮点数会打包成四个byte
    #    // 方法一：用 float 指针强制转换
    #    float value;
    #    memcpy(&value, rx_buffer, sizeof(float));
    full_data = frame_head + data_body + frame_tail
    while True:
        port.send_data(full_data)
        print(len(full_data))
        print("发送了:", full_data.hex())
        time.sleep(0.1)
    port.close_port()


def imu_callback(msg):
    global current_angle, origin_yaw, has_origin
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
        test_data.append(7.98)
        port.send_data(test_data)
        rate.sleep()


if __name__ == "__main__":
    main()
