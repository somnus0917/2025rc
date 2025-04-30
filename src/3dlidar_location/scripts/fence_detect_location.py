#!/usr/bin/env python3
# coding=utf-8

import rospy
import numpy as np
import sensor_msgs.point_cloud2 as pc2
from sensor_msgs.msg import PointCloud2, Imu
from std_msgs.msg import Header
import tf.transformations as tf_trans
from sklearn.linear_model import RANSACRegressor
import math

class FenceDetector:
    def __init__(self):
        rospy.init_node('fence_detector_with_imu', anonymous=True)

        rospy.Subscriber("/livox/lidar", PointCloud2, self.point_cloud_callback)
        rospy.Subscriber("/livox/imu", Imu, self.imu_callback)

        self.current_yaw = 0.0  

        rospy.loginfo("Fence Detector Initialized.")

    def imu_callback(self, imu_msg):
        # 提取四元数
        q = imu_msg.orientation
        quaternion = [q.x, q.y, q.z, q.w]

        _, _, yaw = tf_trans.euler_from_quaternion(quaternion)
        self.current_yaw = np.degrees(yaw)  # 转换成度
        self.current_yaw = (self.current_yaw + 360) % 360  # 保持在 0-360 范围

    def point_cloud_callback(self, cloud_msg):
        # 将PointCloud2转成numpy数组
        points = []
        for p in pc2.read_points(cloud_msg, field_names=("x", "y", "z"), skip_nans=True):
            points.append([p[0], p[1], p[2]])

        points = np.array(points)

        if points.shape[0] < 10:
            rospy.logwarn("Too few points, skipping frame.")
            return

        # 只取x, y
        xy_points = points[:, :2]

        # 用RANSAC拟合多个直线
        lines = self.detect_lines(xy_points)

        detected_fences = []

        for line in lines:
            angle, distance = self.analyze_line(line)

            # 将angle调整到绝对方向，考虑IMU角度
            absolute_angle = (angle + self.current_yaw) % 360

            # 判断是x方向还是y方向
            if (abs(absolute_angle % 180) < 15) or (abs((absolute_angle % 180) - 180) < 15):
                direction = 'x'
            elif abs((absolute_angle - 90) % 180) < 15:
                direction = 'y'
            else:
                rospy.loginfo("Line skipped: ambiguous direction.")
                continue

            detected_fences.append({
                'direction': direction,
                'distance': distance
            })

        # 打印检测结果
        self.report_result(detected_fences)

    def detect_lines(self, points):
        """
        用RANSAC拟合多条直线。
        简化起见，这里只提取1-2条主干直线。
        """
        lines = []
        remaining_points = points.copy()

        for _ in range(2):  # 最多找两条直线
            if remaining_points.shape[0] < 10:
                break

            model = RANSACRegressor(residual_threshold=0.05)
            X = remaining_points[:, 0].reshape(-1, 1)
            y = remaining_points[:, 1]
            model.fit(X, y)

            inlier_mask = model.inlier_mask_
            if np.sum(inlier_mask) < 10:
                break

            inlier_points = remaining_points[inlier_mask]
            lines.append(inlier_points)

            # 移除已经拟合过的内点
            remaining_points = remaining_points[~inlier_mask]

        return lines

    def analyze_line(self, points):
        """
        分析一条直线，返回其角度和到原点的距离
        """
        x = points[:, 0]
        y = points[:, 1]

        # 拟合直线参数
        A = np.vstack([x, np.ones_like(x)]).T
        m, c = np.linalg.lstsq(A, y, rcond=None)[0]

        angle = math.atan(m)
        angle_deg = np.degrees(angle)

        # 计算直线到原点的垂直距离
        # 直线一般式 Ax + By + C = 0, 其中 A=-m, B=1, C=-c
        dist = abs(-m * 0 + 1 * 0 - c) / (math.sqrt(m**2 + 1))

        return angle_deg, dist

    def report_result(self, fences):
        rospy.loginfo("====== Fence Detection Result ======")
        rospy.loginfo("Current IMU Yaw: {:.2f} deg".format(self.current_yaw))
        for idx, fence in enumerate(fences):
            rospy.loginfo("Fence {}: Direction={}, Distance={:.2f} meters".format(
                idx, fence['direction'], fence['distance']
            ))
        rospy.loginfo("=====================================")

if __name__ == '__main__':
    try:
        fd = FenceDetector()
        rospy.spin()
    except rospy.ROSInterruptException:
        pass
