import serial
import struct


class SerialPortHandler:
    def __init__(self, port="COM3", baudrate=115200, timeout=2):
        self.port = port
        self.baudrate = baudrate
        self.timeout = timeout
        self.ser = None

    def open_port(self):
        try:
            self.ser = serial.Serial(self.port, self.baudrate, timeout=self.timeout)
        except Exception as exc:
            print(f"串口打开异常: {exc}")

    def close_port(self):
        if self.ser:
            self.ser.close()

    def send_data(self, send_data):
        if self.ser and self.ser.isOpen():
            # 构造发送的帧头 (0x0a) 和帧尾 (0x0b)
            frame_head = bytes([0x0A, 0x0B])  # 帧头
            frame_tail = bytes([0x0C])  # 帧尾

            # 将每个浮动点数转换为字节，使用 struct.pack 将其打包
            data_body = b"".join(
                struct.pack("f", x) for x in send_data
            )  # 'f' 格式表示浮动点数

            # 在数据前后加上帧头和帧尾
            full_data = frame_head + data_body + frame_tail

            # 发送数据
            self.ser.write(full_data)
            print(len(full_data))
            print("发送成功:", full_data.hex())  # 打印发送的十六进制数据
        else:
            print("发送失败！串口未打开。")


# 示例使用：
if __name__ == "__main__":
    handler = SerialPortHandler(port="COM3", baudrate=115200, timeout=2)
    handler.open_port()

    # 发送浮动点数数据
    send_data = [1.23, 4.56, 7.89]  # 示例浮动点数数据
    handler.send_data(send_data)

    handler.close_port()
