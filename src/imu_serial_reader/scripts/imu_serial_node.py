#!/usr/bin/env python3
# -*- coding: utf-8 -*-

import rospy
import serial
import struct
import math
from sensor_msgs.msg import Imu
from std_msgs.msg import Header
from serial import EIGHTBITS, PARITY_NONE, STOPBITS_ONE

PI = math.pi
FRAME_HEAD = "fc"
TYPE_AHRS = "41"
AHRS_LEN = "30"  # 48 字节


def read_imu_data(ser):
    while not rospy.is_shutdown():
        if ser.read().hex() != FRAME_HEAD:
            continue
        head_type = ser.read().hex()
        ser.read(3)  # length, sn, crc8
        ser.read(2)  # crc16_H, crc16_L

        if head_type == TYPE_AHRS:
            data_s = ser.read(int(AHRS_LEN, 16))
            if len(data_s) == 48:
                try:
                    AHRS_DATA = struct.unpack("10f ii", data_s)
                    yaw = AHRS_DATA[5]
                    pitch = AHRS_DATA[4]
                    roll = AHRS_DATA[3]

                    # 创建并发布 IMU 消息
                    imu_msg = Imu()
                    imu_msg.header = Header()
                    imu_msg.header.stamp = rospy.Time.now()
                    imu_msg.header.frame_id = "imu_link"

                    # 使用欧拉角转换为四元数
                    q = euler_to_quaternion(roll, pitch, yaw)
                    imu_msg.orientation.x = q[0]
                    imu_msg.orientation.y = q[1]
                    imu_msg.orientation.z = q[2]
                    imu_msg.orientation.w = q[3]

                    imu_pub.publish(imu_msg)

                except struct.error:
                    rospy.logwarn("IMU 数据解析失败")
            else:
                rospy.logwarn("接收到的数据长度不正确")


def euler_to_quaternion(roll, pitch, yaw):
    cy = math.cos(yaw * 0.5)
    sy = math.sin(yaw * 0.5)
    cp = math.cos(pitch * 0.5)
    sp = math.sin(pitch * 0.5)
    cr = math.cos(roll * 0.5)
    sr = math.sin(roll * 0.5)

    qx = sr * cp * cy - cr * sp * sy
    qy = cr * sp * cy + sr * cp * sy
    qz = cr * cp * sy - sr * sp * cy
    qw = cr * cp * cy + sr * sp * sy
    return (qx, qy, qz, qw)


if __name__ == "__main__":
    rospy.init_node("imu_serial_node", anonymous=True)

    port = rospy.get_param("~port", "/dev/ttyACM10")
    bps = rospy.get_param("~baudrate", 921600)
    timeout = rospy.get_param("~timeout", 1.0)

    try:
        ser = serial.Serial(
            port=port,
            baudrate=bps,
            bytesize=EIGHTBITS,
            parity=PARITY_NONE,
            stopbits=STOPBITS_ONE,
            timeout=timeout,
        )
    except serial.SerialException as e:
        rospy.logerr(f"串口打开失败: {e}")
        exit(1)

    imu_pub = rospy.Publisher("/imu", Imu, queue_size=10)

    rospy.loginfo(f"IMU 串口读取节点已启动，端口: {port}, 话题: /imu")
    read_imu_data(ser)
