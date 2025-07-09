#!/usr/bin/env python3
# coding=utf-8

import rospy
import math
import tf
import numpy as np
from tf.transformations import euler_from_quaternion, quaternion_from_euler
from geometry_msgs.msg import PoseWithCovarianceStamped, TransformStamped
from nav_msgs.msg import Odometry  # 添加这个import
import tf2_ros
from port import SerialPorter

# 全局变量定义
current_angle = 0  # 当前机器人角度，顺时针为正方向
has_origin = False  # 是否有初始位置和角度
origin_x = 0.0
origin_y = 0.0
origin_yaw = 0.0

# 场地信息
field = {"length": 7.5, "width": 8}  # 场地的长和宽
blankt = {"x": field["width"] / 2, "y": field["length"] - 0.735}  # 球框的世界坐标

# 机器人位置
robot_position = {"x": 0.0, "y": 0.0, "yaw": 0.0}

# SLAM定位数据
slam_position = {"x": 0.0, "y": 0.0, "yaw": 0.0}


def normalize_angle(angle):
    """将角度归一化到 [-pi, pi]"""
    return math.atan2(math.sin(angle), math.cos(angle))


def slam_callback(msg: Odometry):
    """处理SLAM定位数据回调函数"""
    global \
        current_angle, \
        origin_x, \
        origin_y, \
        origin_yaw, \
        has_origin, \
        slam_position, \
        robot_position

    # 提取位置信息
    position = msg.pose.pose.position
    orientation = msg.pose.pose.orientation
    # 转换四元数为欧拉角
    _, _, yaw = euler_from_quaternion(
        [orientation.x, orientation.y, orientation.z, orientation.w]
    )

    # 更新SLAM位置
    slam_position["x"] = position.x
    slam_position["y"] = position.y
    slam_position["yaw"] = yaw

    if not has_origin:
        # 设置初始位置和角度
        origin_x = position.x
        origin_y = position.y
        origin_yaw = yaw

        robot_position["x"] = 0.0
        robot_position["y"] = 0.0
        robot_position["yaw"] = 0.0
        current_angle = 0.0

        has_origin = True
        rospy.loginfo("已设置初始位置和角度")
    else:
        # 计算相对于初始位置的偏移
        delta_x = position.x - origin_x
        delta_y = position.y - origin_y
        delta_yaw = normalize_angle(yaw - origin_yaw)

        # 更新机器人位置（相对于初始位置）
        robot_position["x"] = delta_x
        robot_position["y"] = delta_y
        robot_position["yaw"] = math.degrees(delta_yaw)
        current_angle = math.degrees(delta_yaw)


def calculate_robot_position_from_slam(port: SerialPorter):
    """基于SLAM数据计算机器人位置和目标信息"""
    global robot_position, slam_position

    if not has_origin:
        rospy.logwarn("等待SLAM数据初始化...")
        return

    # 使用SLAM提供的绝对位置
    # 假设SLAM坐标系与场地坐标系对齐，或者进行坐标转换
    # 这里需要根据实际情况调整坐标转换关系

    # 方法1: 直接使用SLAM位置（如果SLAM坐标系与场地坐标系一致）
    absolute_x = slam_position["x"]
    absolute_y = slam_position["y"]
    current_yaw = slam_position["yaw"]

    # 方法2: 如果需要坐标转换，可以使用以下方式
    # 例如，如果SLAM坐标系需要平移和旋转到场地坐标系
    # transform_to_field_coordinates(slam_position["x"], slam_position["y"], slam_position["yaw"])

    # 计算到篮筐的距离和角度
    distance_to_basket = math.sqrt(
        (blankt["x"] - absolute_x) ** 2 + (blankt["y"] - absolute_y) ** 2
    )

    target_yaw_angle = math.degrees(
        math.atan2((blankt["x"] - absolute_x), (blankt["y"] - absolute_y))
    )

    # 计算需要旋转的角度
    roll_yaw_angle = target_yaw_angle - math.degrees(current_yaw)
    roll_yaw_angle = normalize_angle(math.radians(roll_yaw_angle))
    roll_yaw_angle = math.degrees(roll_yaw_angle)

    print(f"[SLAM定位] 绝对坐标x: {absolute_x:.5f}, 绝对坐标y: {absolute_y:.5f}")
    print(f"[SLAM定位] 当前角度: {math.degrees(current_yaw):.2f}°")
    print(f"[SLAM定位] 离篮筐距离: {distance_to_basket:.5f}")
    print(f"[SLAM定位] 目标角度: {target_yaw_angle:.2f}°")
    print(f"[SLAM定位] 还需要旋转的角度: {roll_yaw_angle:.2f}°")

    # 发送数据给下位机
    current_angle_radian = current_yaw
    target_angles_radian = math.radians(target_yaw_angle)
    data2send = [current_angle_radian, distance_to_basket, target_yaw_angle]
    port.send_data(data2send)
    print(f"发送数据: {data2send}")


def transform_to_field_coordinates(slam_x, slam_y, slam_yaw):
    """
    将SLAM坐标系转换为场地坐标系
    这个函数需要根据实际的坐标系关系进行调整
    """
    # 示例：假设需要进行坐标转换
    # 这里需要根据实际情况填写转换矩阵

    # 假设场地坐标系相对于SLAM坐标系有一个固定的变换
    # field_origin_in_slam = {"x": 0.0, "y": 0.0, "yaw": 0.0}  # 场地原点在SLAM坐标系中的位置

    # 简单示例：直接使用SLAM坐标
    field_x = slam_x
    field_y = slam_y
    field_yaw = slam_yaw

    return field_x, field_y, field_yaw


def publish_tf():
    """发布TF树"""
    br = tf2_ros.TransformBroadcaster()

    # 发布 odom -> base_link 变换
    t = TransformStamped()
    t.header.stamp = rospy.Time.now()
    t.header.frame_id = "odom"
    t.child_frame_id = "base_link"
    t.transform.translation.x = robot_position["x"]
    t.transform.translation.y = robot_position["y"]
    t.transform.translation.z = 0.0
    q = quaternion_from_euler(0, 0, math.radians(robot_position["yaw"]))
    t.transform.rotation.x = q[0]
    t.transform.rotation.y = q[1]
    t.transform.rotation.z = q[2]
    t.transform.rotation.w = q[3]
    br.sendTransform(t)


def main():
    # 修复1：添加错误处理和更详细的日志
    try:
        rospy.init_node("mid360_localization", anonymous=True)
        rospy.loginfo("节点 'mid360_localization' 初始化成功")

        # 修复3：增加串口连接检查
        try:
            port = SerialPorter("/dev/ttyUSB0")
            port.open_port()
            rospy.loginfo("串口连接成功")
        except Exception as e:
            rospy.logerr(f"串口连接失败: {e}")
            rospy.loginfo("程序将继续运行，但不会发送串口数据")
            port = None

        # 修复4：添加话题存在性检查
        topics = rospy.get_published_topics()
        topic_exists = False
        for topic, msg_type in topics:
            if topic == "/aft_mapped_to_init":
                topic_exists = True
                break

        if not topic_exists:
            rospy.logwarn(
                "话题 '/aft_mapped_to_init' 不存在，请检查SLAM节点是否正常运行"
            )
            rospy.loginfo("等待话题发布...")

        # 订阅SLAM定位话题
        rospy.Subscriber(
            "/aft_mapped_to_init",
            Odometry,
            slam_callback,
            queue_size=10,
        )
        rospy.loginfo("订阅话题 '/aft_mapped_to_init' 成功")

        rate = rospy.Rate(10)  # 10Hz

        rospy.loginfo("等待SLAM数据初始化...")

        # 修复5：添加超时机制
        timeout = 60.0  # 60秒超时
        start_time = rospy.Time.now()

        while not has_origin and not rospy.is_shutdown():
            current_time = rospy.Time.now()
            if (current_time - start_time).to_sec() > timeout:
                rospy.logerr("等待SLAM数据超时，请检查:")
                rospy.logerr("1. SLAM节点是否正常运行")
                rospy.logerr("2. 话题 '/aft_mapped_to_init' 是否正常发布")
                rospy.logerr("3. 传感器数据是否正常")
                return

            rospy.sleep(0.1)

        if has_origin:
            rospy.loginfo("已接收到SLAM数据...")
            rospy.loginfo("等待数据稳定...")
            rospy.sleep(2)

            rospy.loginfo("开始定位循环...")

            while not rospy.is_shutdown():
                if port is not None:
                    calculate_robot_position_from_slam(port=port)
                else:
                    # 如果没有串口，仍然计算和显示位置信息
                    calculate_robot_position_from_slam_no_serial()

                # publish_tf()  # 如果需要发布TF树，取消注释
                rate.sleep()

    except rospy.ROSInterruptException:
        rospy.loginfo("接收到ROS中断信号")
    except KeyboardInterrupt:
        rospy.loginfo("接收到键盘中断信号，正在关闭...")
    except Exception as e:
        rospy.logerr(f"程序运行出错: {e}")
    finally:
        if "port" in locals() and port is not None:
            port.close_port()
            rospy.loginfo("关闭串口")
        rospy.loginfo("程序结束")


def calculate_robot_position_from_slam_no_serial():
    """不使用串口时的位置计算函数"""
    global robot_position, slam_position

    if not has_origin:
        rospy.logwarn("等待SLAM数据初始化...")
        return

    # 使用SLAM提供的绝对位置
    absolute_x = slam_position["x"]
    absolute_y = slam_position["y"]
    current_yaw = slam_position["yaw"]

    # 计算到篮筐的距离和角度
    distance_to_basket = math.sqrt(
        (blankt["x"] - absolute_x) ** 2 + (blankt["y"] - absolute_y) ** 2
    )

    target_yaw_angle = math.degrees(
        math.atan2((blankt["x"] - absolute_x), (blankt["y"] - absolute_y))
    )

    # 计算需要旋转的角度
    roll_yaw_angle = target_yaw_angle - math.degrees(current_yaw)
    roll_yaw_angle = normalize_angle(math.radians(roll_yaw_angle))
    roll_yaw_angle = math.degrees(roll_yaw_angle)

    print(f"[SLAM定位] 绝对坐标x: {absolute_x:.5f}, 绝对坐标y: {absolute_y:.5f}")
    print(f"[SLAM定位] 当前角度: {math.degrees(current_yaw):.2f}°")
    print(f"[SLAM定位] 离篮筐距离: {distance_to_basket:.5f}")
    print(f"[SLAM定位] 目标角度: {target_yaw_angle:.2f}°")
    print(f"[SLAM定位] 还需要旋转的角度: {roll_yaw_angle:.2f}°")


if __name__ == "__main__":
    main()
