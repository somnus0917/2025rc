#!/usr/bin/env python
# -*- coding: utf-8 -*-

import rospy
import numpy as np
import message_filters
from sensor_msgs.msg import LaserScan
import math
import tf
from geometry_msgs.msg import TransformStamped
import tf2_ros


def DEG2RAD(x):
    return x * math.pi / 180.0


class LaserDouble:
    def __init__(self):
        # 初始化节点
        rospy.init_node("laser_double", anonymous=False)
        rospy.loginfo("激光雷达融合节点初始化")

        # 在脚本内部直接定义所有参数
        self.frame_id = "laser"  # 雷达输出frame_id
        self.scan_topic = "scan"  # 雷达输出话题
        self.scan1_topic = "RightLidar/scan"  # 雷达1话题
        self.scan2_topic = "LeftLidar/scan"  # 雷达2话题

        # 雷达1的原始坐标系名称
        self.lidar1_frame = "lidar1_frame"
        # 雷达2的原始坐标系名称
        self.lidar2_frame = "lidar2_frame"

        self.truncated_mode = 1  # 0:两雷达不屏蔽角度 1:两雷达屏蔽角度

        # 雷达1参数
        self.lidar1_rotate = 180.0  # 雷达1坐标旋转角度,小车前方为0度角，正方向为顺时针
        self.lidar1_xoffset = -0.30  # 雷达1坐标原点x轴偏移距离
        self.lidar1_yoffset = 0.30  # 雷达1坐标原点y轴偏移距离
        self.disable_angle_min_range1 = [
            150
        ]  # 雷达1屏蔽角度左值（角度顺时针方向，支持多角度屏蔽）
        self.disable_angle_max_range1 = [
            210
        ]  # 雷达1屏蔽角度右值（角度顺时针方向，支持多角度屏蔽）
        self.flipped_lidar1 = False  # 雷达1是否倒放

        # 雷达2参数
        self.lidar2_rotate = 0.0  # 雷达2坐标旋转角度,小车前方为0度角，正方向为顺时针
        self.lidar2_xoffset = -0.30  # 雷达2坐标原点x轴偏移距离
        self.lidar2_yoffset = 0.0  # 雷达2坐标原点y轴偏移距离
        self.disable_angle_min_range2 = [
            150
        ]  # 雷达2屏蔽角度左值（角度顺时针方向，支持多角度屏蔽）
        self.disable_angle_max_range2 = [
            210
        ]  # 雷达2屏蔽角度右值（角度顺时针方向，支持多角度屏蔽）
        self.flipped_lidar2 = False  # 雷达2是否倒放

        # 应用旋转变换，与原始代码相同
        self.lidar1_rotate_rad = DEG2RAD((360 - self.lidar1_rotate) + 90)
        self.lidar2_rotate_rad = DEG2RAD((360 - self.lidar2_rotate) + 90)

        # 初始化TF广播器
        self.tf_broadcaster = tf2_ros.TransformBroadcaster()

        # 发布者
        self.scan_pub = rospy.Publisher(self.scan_topic, LaserScan, queue_size=1000)

        # 带同步的订阅者
        sub_scan1 = message_filters.Subscriber(
            self.scan1_topic, LaserScan, tcp_nodelay=True
        )
        sub_scan2 = message_filters.Subscriber(
            self.scan2_topic, LaserScan, tcp_nodelay=True
        )

        # 同步消息
        sync = message_filters.ApproximateTimeSynchronizer(
            [sub_scan1, sub_scan2], 10, 0.1
        )
        sync.registerCallback(self.callback)

        rospy.loginfo(f"已订阅 {self.scan1_topic} 和 {self.scan2_topic}")
        rospy.loginfo(f"发布到 {self.scan_topic}")
        rospy.loginfo(
            f"雷达1倒置: {self.flipped_lidar1}, 雷达2倒置: {self.flipped_lidar2}"
        )

        self.angle_max = 0
        self.angle_min = 0
        self.angle_increment = 0
        self.node_count = 0

        # 上次发布TF的时间
        self.last_tf_time = rospy.Time(0)
        # TF发布间隔（秒）
        self.tf_interval = rospy.Duration(0.1)  # 10Hz

    def publish_tf(self, timestamp):
        """发布坐标转换关系"""
        # 检查是否需要发布TF（控制频率）
        now = timestamp
        if (now - self.last_tf_time) < self.tf_interval:
            return

        self.last_tf_time = now

        # 发布雷达1到融合坐标系的转换
        self.publish_lidar_tf(
            now,
            self.frame_id,  # 父坐标系（融合后的坐标系）
            self.lidar1_frame,  # 子坐标系（雷达1）
            self.lidar1_xoffset,
            self.lidar1_yoffset,
            0.0,  # z轴偏移
            self.lidar1_rotate_rad,
            self.flipped_lidar1,
        )

        # 发布雷达2到融合坐标系的转换
        self.publish_lidar_tf(
            now,
            self.frame_id,  # 父坐标系（融合后的坐标系）
            self.lidar2_frame,  # 子坐标系（雷达2）
            self.lidar2_xoffset,
            self.lidar2_yoffset,
            0.0,  # z轴偏移
            self.lidar2_rotate_rad,
            self.flipped_lidar2,
        )

    def publish_lidar_tf(
        self, timestamp, parent_frame, child_frame, x, y, z, rotation_z, flipped
    ):
        """发布单个雷达的TF转换"""
        transform = TransformStamped()
        transform.header.stamp = timestamp
        transform.header.frame_id = parent_frame
        transform.child_frame_id = child_frame

        # 设置平移部分
        transform.transform.translation.x = x
        transform.transform.translation.y = y
        transform.transform.translation.z = z

        # 计算旋转四元数
        # 如果雷达倒置，添加绕Y轴旋转180度的变换
        if flipped:
            # 绕Y轴旋转180度的四元数
            flip_quaternion = tf.transformations.quaternion_from_euler(0, math.pi, 0)
            # 绕Z轴旋转的四元数
            rot_quaternion = tf.transformations.quaternion_from_euler(0, 0, rotation_z)
            # 组合两个旋转（先绕Y轴翻转，再绕Z轴旋转）
            final_quaternion = tf.transformations.quaternion_multiply(
                rot_quaternion, flip_quaternion
            )
        else:
            # 只有绕Z轴的旋转
            final_quaternion = tf.transformations.quaternion_from_euler(
                0, 0, rotation_z
            )

        transform.transform.rotation.x = final_quaternion[0]
        transform.transform.rotation.y = final_quaternion[1]
        transform.transform.rotation.z = final_quaternion[2]
        transform.transform.rotation.w = final_quaternion[3]

        # 发布转换
        self.tf_broadcaster.sendTransform(transform)

    def callback(self, msg1, msg2):
        # 获取消息时间戳用于TF发布
        current_time = rospy.Time.now()

        # 更新原始雷达帧ID
        if msg1.header.frame_id:
            self.lidar1_frame = msg1.header.frame_id
        if msg2.header.frame_id:
            self.lidar2_frame = msg2.header.frame_id

        # 发布TF转换
        self.publish_tf(current_time)

        # 处理第一个雷达数据
        self.angle_max = msg1.angle_max
        self.angle_min = msg1.angle_min
        self.angle_increment = msg1.angle_increment
        self.node_count = round(
            (self.angle_max - self.angle_min) / self.angle_increment
        )

        # 创建用于合并数据的点云
        pointcloud = []

        # 将scan1消息转换为点云
        for i in range(int(self.node_count)):
            # 如果没有障碍物则跳过
            if math.isinf(msg1.ranges[i]):
                continue

            new_point_angle = msg1.angle_min + msg1.angle_increment * i

            # 如果雷达倒置，需要调整角度
            if self.flipped_lidar1:
                # 倒置时，角度需要反转
                new_point_angle = -new_point_angle

            # 如果启用了截断模式则应用
            if self.truncated_mode == 1:
                flag_truncate = 0
                for j in range(len(self.disable_angle_max_range1)):
                    # 将角度转换为度数进行比较
                    angle_deg = new_point_angle * 180 / math.pi
                    if angle_deg <= -(
                        self.disable_angle_min_range1[j] - 180
                    ) and angle_deg >= -(self.disable_angle_max_range1[j] - 180):
                        flag_truncate = 1
                        break
                if flag_truncate:
                    continue

            x = msg1.ranges[i] * math.cos(new_point_angle)
            y = msg1.ranges[i] * math.sin(new_point_angle)

            # 应用变换
            rotated_x = (
                x * math.cos(self.lidar1_rotate_rad)
                - y * math.sin(self.lidar1_rotate_rad)
                + self.lidar1_xoffset
            )
            rotated_y = (
                x * math.sin(self.lidar1_rotate_rad)
                + y * math.cos(self.lidar1_rotate_rad)
                + self.lidar1_yoffset
            )

            # 存储变换后的点及其强度
            intensity = msg1.intensities[i] if i < len(msg1.intensities) else 0
            pointcloud.append((rotated_x, rotated_y, 0.0, intensity))

        # 处理第二个雷达数据
        self.angle_max = msg2.angle_max
        self.angle_min = msg2.angle_min
        self.angle_increment = msg2.angle_increment
        self.node_count = round(
            (self.angle_max - self.angle_min) / self.angle_increment
        )

        # 将scan2消息转换为点云
        for i in range(int(self.node_count)):
            # 如果没有障碍物则跳过
            if math.isinf(msg2.ranges[i]):
                continue

            new_point_angle = msg2.angle_min + msg2.angle_increment * i

            # 如果雷达倒置，需要调整角度
            if self.flipped_lidar2:
                # 倒置时，角度需要反转
                new_point_angle = -new_point_angle

            # 如果启用了截断模式则应用
            if self.truncated_mode == 1:
                flag_truncate = 0
                for j in range(len(self.disable_angle_max_range2)):
                    # 将角度转换为度数进行比较
                    angle_deg = new_point_angle * 180 / math.pi
                    if angle_deg <= -(
                        self.disable_angle_min_range2[j] - 180
                    ) and angle_deg >= -(self.disable_angle_max_range2[j] - 180):
                        flag_truncate = 1
                        break
                if flag_truncate:
                    continue

            x = msg2.ranges[i] * math.cos(new_point_angle)
            y = msg2.ranges[i] * math.sin(new_point_angle)

            # 应用变换
            rotated_x = (
                x * math.cos(self.lidar2_rotate_rad)
                - y * math.sin(self.lidar2_rotate_rad)
                + self.lidar2_xoffset
            )
            rotated_y = (
                x * math.sin(self.lidar2_rotate_rad)
                + y * math.cos(self.lidar2_rotate_rad)
                + self.lidar2_yoffset
            )

            # 存储变换后的点及其强度
            intensity = msg2.intensities[i] if i < len(msg2.intensities) else 0
            pointcloud.append((rotated_x, rotated_y, 0.0, intensity))

        # 创建LaserScan消息
        scan_msg = LaserScan()
        scan_msg.header.stamp = current_time
        scan_msg.header.frame_id = self.frame_id
        scan_msg.angle_min = self.angle_min
        scan_msg.angle_max = self.angle_max
        scan_msg.angle_increment = self.angle_increment
        scan_msg.scan_time = (current_time - scan_msg.header.stamp).to_sec()
        scan_msg.time_increment = scan_msg.scan_time / float(self.node_count)
        scan_msg.range_min = min(msg1.range_min, msg2.range_min)
        scan_msg.range_max = max(msg1.range_max, msg2.range_max)

        # 用默认值初始化ranges和intensities
        scan_msg.ranges = [float("inf")] * int(self.node_count)
        scan_msg.intensities = [0.0] * int(self.node_count)

        # 将点投影到激光扫描上
        for point in pointcloud:
            x, y, z, intensity = point

            # 计算距离和角度
            range_val = math.hypot(x, y)
            angle = math.atan2(y, x)

            # 计算扫描数组中的索引
            index = round((angle - scan_msg.angle_min) / scan_msg.angle_increment)

            # 如果在边界内且距离更小，则更新
            if 0 <= index < int(self.node_count):
                if range_val < scan_msg.ranges[index]:
                    scan_msg.ranges[index] = range_val
                    # 根据原始代码注释，M10没有强度值
                    scan_msg.intensities[index] = 0

        # 发布合并后的扫描
        self.scan_pub.publish(scan_msg)


if __name__ == "__main__":
    try:
        node = LaserDouble()
        rospy.loginfo("激光雷达融合节点启动成功，开始运行...")
        rospy.spin()
    except rospy.ROSInterruptException:
        rospy.loginfo("激光雷达融合节点已停止")
