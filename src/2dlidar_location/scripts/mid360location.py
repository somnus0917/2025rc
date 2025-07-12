#!/usr/bin/env python3
# coding=utf-8

import rospy
import math
import tf
import numpy as np
from tf.transformations import euler_from_quaternion, quaternion_from_euler
from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import Odometry
import tf2_ros
from port import SerialPorter
from server import UDPServer
from datetime import datetime
import time

# 场地信息
field = {"length": 15, "width": 8}
blankt = {"x": field["width"] / 2, "y": field["length"] - 0.905}

# 坐标数据
slam_position = {"x": 0.0, "y": 0.0, "z": 0.0, "yaw": 0.0}
robot_position_world = {"x": 0.0, "y": 0.0, "z": 0.0, "yaw": 0.0}
robot_position = {"x": 0.0, "y": 0.0, "yaw": 0.0}
other_position = {}

current_angle = 0  # 当前角度（°）
# server = UDPServer()


def normalize_angle(angle):
    """将角度归一化到 [-pi, pi]"""
    return math.atan2(math.sin(angle), math.cos(angle))


def slam_callback(msg: Odometry):
    """处理/robot_pose话题（相对坐标）"""
    global slam_position, robot_position, current_angle

    position = msg.pose.pose.position
    orientation = msg.pose.pose.orientation
    _, _, yaw = euler_from_quaternion(
        [orientation.x, orientation.y, orientation.z, orientation.w]
    )
    
    slam_position["x"] = position.x
    slam_position["y"] = position.y
    slam_position["z"] = position.z
    slam_position["yaw"] = yaw

    robot_position["x"] = position.x
    robot_position["y"] = position.y
    robot_position["yaw"] = math.degrees(yaw)
    current_angle = math.degrees(yaw)


def robot_world_callback(msg: Odometry):
    """处理/robot_pose_world话题（世界坐标）"""
    global robot_position_world

    position = msg.pose.pose.position
    orientation = msg.pose.pose.orientation
    _, _, yaw = euler_from_quaternion(
        [orientation.x, orientation.y, orientation.z, orientation.w]
    )
    robot_position_world["x"] = position.x
    robot_position_world["y"] = position.y
    robot_position_world["z"] = position.z
    robot_position_world["yaw"] = yaw
    print(yaw)

# def trans_position():
#     """UDP通信：向外发送当前slam_position并接收对方位姿"""
#     global other_position

#     def custom_data_handler(message):
#         print("\n[自定义回调] 收到消息：")
#         print(f"  发送方: {message.get('sender')}")
#         print(f"  时间: {message.get('timestamp')}")
#         print(f"  内容: {message.get('data')}")
#         other_position.update(message["data"]["pose"])

#     server.add_data_handler(custom_data_handler)
#     server.start()

#     try:
#         while True:
#             pose_data = {
#                 "message_type": "pose",
#                 "timestamp": datetime.now().isoformat(),
#                 "client": "ExternalModule",
#                 "pose": {
#                     "position": {
#                         "x": robot_position_world["x"],
#                         "y": robot_position_world["y"],
#                         "z": robot_position_world["z"],
#                     },
#                     "orientation": {"yaw": robot_position_world["yaw"]},
#                 },
#             }
#             server.send_custom_data(pose_data)
#             print("[发送] pose 数据已发送")
#             time.sleep(0.1)
#     except KeyboardInterrupt:
#         print("\n手动退出，停止服务器...")
#         server.stop()


def calculate_robot_position_from_slam(port: SerialPorter):
    # if slam_position["x"] == 0.0 and slam_position["y"] == 0.0:
    #     rospy.logwarn("SLAM数据尚未更新")
    #     return

    absolute_x = robot_position_world["x"]
    absolute_y = robot_position_world["y"]
    current_yaw = robot_position_world["yaw"]

    distance_to_basket = math.sqrt(
        (blankt["x"] - absolute_x) ** 2 + (blankt["y"] - absolute_y) ** 2
    )

    target_yaw_angle =math.atan2(blankt["x"] - absolute_x, blankt["y"] - absolute_y)
    roll_yaw_angle = normalize_angle(
        math.radians(target_yaw_angle - math.degrees(current_yaw))
    )
    roll_yaw_angle = math.degrees(roll_yaw_angle)

    print(f"[SLAM定位] 绝对坐标x: {absolute_x:.5f}, y: {absolute_y:.5f}")
    print(f"[SLAM定位] 当前角度: {math.degrees(current_yaw):.2f}°")
    print(f"[SLAM定位] 离篮筐距离: {distance_to_basket:.5f}")
    print(f"[SLAM定位] 目标角度: {math.degrees(target_yaw_angle):.2f}°")
    # print(f"[SLAM定位] 还需要旋转: {roll_yaw_angle:.2f}°")

    # 计算传球需要的转向
    
    # 发送数据
    data2send = [
        target_yaw_angle,
        distance_to_basket
    ]
    port.send_data(data2send)
    print(f"发送数据: {data2send}")


def calculate_robot_position_from_slam_no_serial():
    """不使用串口时的调试输出"""
    absolute_x = slam_position["x"]
    absolute_y = slam_position["y"]
    current_yaw = slam_position["yaw"]

    distance_to_basket = math.sqrt(
        (blankt["x"] - absolute_x) ** 2 + (blankt["y"] - absolute_y) ** 2
    )
    target_yaw_angle = math.degrees(
        math.atan2(blankt["x"] - absolute_x, blankt["y"] - absolute_y)
    )
    roll_yaw_angle = normalize_angle(
        math.radians(target_yaw_angle - math.degrees(current_yaw))
    )
    roll_yaw_angle = math.degrees(roll_yaw_angle)

    # print(f"[SLAM定位] x: {absolute_x:.5f}, y: {absolute_y:.5f}")
    # print(f"[SLAM定位] 当前角度: {math.degrees(current_yaw):.2f}°")
    # print(f"[SLAM定位] 距离篮筐: {distance_to_basket:.5f}")
    # print(f"[SLAM定位] 旋转角度: {roll_yaw_angle:.2f}°")


def main():
    try:
        rospy.init_node("mid360_localization", anonymous=True)
        rospy.loginfo("节点初始化成功")

        # 串口初始化
        try:
            port = SerialPorter("/dev/serial_send")
            port.open_port()
            rospy.loginfo("串口连接成功")
        except Exception as e:
            rospy.logerr(f"串口连接失败: {e}")
            port = None

        # 订阅话题
        # rospy.Subscriber("/robot_pose", Odometry, slam_callback, queue_size=10)
        rospy.Subscriber(
            "/robot_pose_world", Odometry, robot_world_callback, queue_size=1
        )
        rospy.loginfo("已订阅话题'/robot_pose_world'")

        # 启动UDP线程（可选，也可以开子线程）
        # import threading
        # threading.Thread(target=trans_position).start()

        rospy.sleep(0.1)  # 等待数据稳定
        rate = rospy.Rate(10)

        while not rospy.is_shutdown():
            if port:
                calculate_robot_position_from_slam(port)
            else:
                calculate_robot_position_from_slam_no_serial()
            rate.sleep()

    except rospy.ROSInterruptException:
        rospy.loginfo("ROS中断")
    except KeyboardInterrupt:
        rospy.loginfo("键盘中断，退出程序")
    finally:
        if "port" in locals() and port:
            port.close_port()
            rospy.loginfo("串口已关闭")
        rospy.loginfo("程序已退出")


if __name__ == "__main__":
    main()
