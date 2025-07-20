import serial
import struct
import rospy
from sensor_msgs.msg import Imu
import math
from tf.transformations import euler_from_quaternion, quaternion_from_euler
import time
import threading

current_radian = 0


class SerialPorter:
    def __init__(self, port="/dev/ttyUSB0", baudrate=115200, timeout=2):
        self.port = port
        self.baudrate = baudrate
        self.timeout = timeout
        self.ser = None
        self._recv_thread = None
        self._running = False
        self.last_bool = None  # 存储最近接收到的布尔值
        self._last_read_bool = None  # 新增部分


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
        self._running = False
        if self._recv_thread and self._recv_thread.is_alive():
            self._recv_thread.join()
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
            print("发送了:", full_data.hex())

    def _receive_loop(self):
        while self._running and self.ser and self.ser.is_open:
            try:
                if self.ser.in_waiting >= 3:
                    head = self.ser.read(1)
                    if head != b'\x0A':
                        continue

                    bool_byte = self.ser.read(1)
                    tail = self.ser.read(1)
                    if tail != b'\x0B':
                        continue

                    bool_value = bool_byte == b'\x01'  # 0x01为True， 0x00为False
                    self.last_bool = bool_value
                    print(f"接收到布尔值: {bool_value}")
            except Exception as e:
                print(f"接收异常: {e}")

    def start_receiving(self):
        if not self.ser or not self.ser.is_open:
            print("串口未打开")
            return False

        self._running = True
        self._recv_thread = threading.Thread(target=self._receive_loop, daemon=True)
        self._recv_thread.start()
        print("接收线程已启动")
        return True

    def get_latest_bool(self):
        return self.last_bool

    def has_bool_changed(self):
        if self.last_bool != self._last_read_bool:
            self._last_read_bool = self.last_bool
            return True
        return False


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
        test_data.append(current_radian)
        port.send_data(test_data)


if __name__ == "__main__":
    main()
