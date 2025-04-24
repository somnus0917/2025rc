#!/usr/bin/env python

import rospy
import numpy as np
from sensor_msgs.msg import PointCloud2, Imu
from nav_msgs.msg import Odometry
import sensor_msgs.point_cloud2 as pc2
from geometry_msgs.msg import Point32, TransformStamped
import tf2_ros
import struct
import time
from std_msgs.msg import Header

class PointLIOSimulator:
    def __init__(self):
        rospy.init_node('pointlio_simulator')
        
        # 参数设置
        self.freq = rospy.get_param('~publish_freq', 10.0)  # 发布频率
        self.frame_id = rospy.get_param('~frame_id', 'lidar_link')
        self.odom_frame_id = rospy.get_param('~odom_frame_id', 'odom')
        
        # 创建发布器
        self.pointcloud_pub = rospy.Publisher('/cloud_registered', PointCloud2, queue_size=10)
        self.imu_pub = rospy.Publisher('/imu/data', Imu, queue_size=100)
        self.odom_pub = rospy.Publisher('/odometry/imu', Odometry, queue_size=10)
        
        # TF广播器
        self.tf_broadcaster = tf2_ros.TransformBroadcaster()
        
        # 初始化位姿和轨迹
        self.current_position = [0.0, 0.0, 0.0]
        self.current_orientation = [0.0, 0.0, 0.0, 1.0]  # 四元数 x,y,z,w
        self.trajectory_radius = 5.0
        self.angle = 0.0
        
        # 定时器
        self.timer = rospy.Timer(rospy.Duration(1.0/self.freq), self.timer_callback)
        rospy.loginfo("PointLIO simulator started")

    def create_point_cloud(self):
        """创建一个模拟的点云"""
        header = Header()
        header.stamp = rospy.Time.now()
        header.frame_id = self.frame_id
        
        # 生成简单的点云数据 - 这里模拟一个平面
        n_points = 1000
        points = []
        for i in range(n_points):
            # 生成一些围绕当前位置的随机点
            x = np.random.uniform(-3, 3) + self.current_position[0]
            y = np.random.uniform(-3, 3) + self.current_position[1]
            z = np.random.uniform(-0.1, 0.1) + self.current_position[2]
            intensity = np.random.uniform(0, 100)
            points.append([x, y, z, intensity])
        
        # 构建点云消息
        fields = [
            pc2.PointField(name='x', offset=0, datatype=pc2.PointField.FLOAT32, count=1),
            pc2.PointField(name='y', offset=4, datatype=pc2.PointField.FLOAT32, count=1),
            pc2.PointField(name='z', offset=8, datatype=pc2.PointField.FLOAT32, count=1),
            pc2.PointField(name='intensity', offset=12, datatype=pc2.PointField.FLOAT32, count=1)
        ]
        
        cloud_msg = pc2.create_cloud(header, fields, points)
        return cloud_msg

    def create_imu_msg(self):
        """创建一个模拟的IMU消息"""
        imu_msg = Imu()
        imu_msg.header.stamp = rospy.Time.now()
        imu_msg.header.frame_id = self.frame_id
        
        # 设置线性加速度
        imu_msg.linear_acceleration.x = np.random.normal(0, 0.1)
        imu_msg.linear_acceleration.y = np.random.normal(0, 0.1)
        imu_msg.linear_acceleration.z = 9.81 + np.random.normal(0, 0.1)
        
        # 设置角速度
        imu_msg.angular_velocity.x = np.random.normal(0, 0.01)
        imu_msg.angular_velocity.y = np.random.normal(0, 0.01)
        imu_msg.angular_velocity.z = 0.1 + np.random.normal(0, 0.01)  # 模拟一个旋转
        
        # 设置方向（四元数）
        imu_msg.orientation.x = self.current_orientation[0]
        imu_msg.orientation.y = self.current_orientation[1]
        imu_msg.orientation.z = self.current_orientation[2]
        imu_msg.orientation.w = self.current_orientation[3]
        
        return imu_msg

    def create_odom_msg(self):
        """创建一个模拟的里程计消息"""
        odom_msg = Odometry()
        odom_msg.header.stamp = rospy.Time.now()
        odom_msg.header.frame_id = self.odom_frame_id
        odom_msg.child_frame_id = self.frame_id
        
        # 设置位置
        odom_msg.pose.pose.position.x = self.current_position[0]
        odom_msg.pose.pose.position.y = self.current_position[1]
        odom_msg.pose.pose.position.z = self.current_position[2]
        
        # 设置方向
        odom_msg.pose.pose.orientation.x = self.current_orientation[0]
        odom_msg.pose.pose.orientation.y = self.current_orientation[1]
        odom_msg.pose.pose.orientation.z = self.current_orientation[2]
        odom_msg.pose.pose.orientation.w = self.current_orientation[3]
        
        # 设置速度（可以根据位置变化计算）
        odom_msg.twist.twist.linear.x = 0.5  # 假设有一个固定速度
        odom_msg.twist.twist.angular.z = 0.1  # 假设有一个固定的角速度
        
        return odom_msg

    def publish_tf(self):
        """发布TF转换"""
        transform = TransformStamped()
        transform.header.stamp = rospy.Time.now()
        transform.header.frame_id = self.odom_frame_id
        transform.child_frame_id = self.frame_id
        
        transform.transform.translation.x = self.current_position[0]
        transform.transform.translation.y = self.current_position[1]
        transform.transform.translation.z = self.current_position[2]
        
        transform.transform.rotation.x = self.current_orientation[0]
        transform.transform.rotation.y = self.current_orientation[1]
        transform.transform.rotation.z = self.current_orientation[2]
        transform.transform.rotation.w = self.current_orientation[3]
        
        self.tf_broadcaster.sendTransform(transform)

    def update_position(self):
        """更新位置信息，模拟一个圆形轨迹"""
        self.angle += 0.01
        if self.angle > 2 * np.pi:
            self.angle -= 2 * np.pi
        
        # 更新位置 - 圆形轨迹
        self.current_position[0] = self.trajectory_radius * np.cos(self.angle)
        self.current_position[1] = self.trajectory_radius * np.sin(self.angle)
        self.current_position[2] = 0.5 * np.sin(self.angle * 0.5)  # 高度变化
        
        # 更新方向 - 朝向圆心的切线方向
        yaw = self.angle + np.pi/2
        # 简单起见，只使用偏航角
        self.current_orientation[0] = 0.0
        self.current_orientation[1] = 0.0
        self.current_orientation[2] = np.sin(yaw/2)
        self.current_orientation[3] = np.cos(yaw/2)

    def timer_callback(self, event):
        """定时器回调函数，发布所有消息"""
        # 更新位置和方向
        self.update_position()
        
        # 发布点云数据
        cloud_msg = self.create_point_cloud()
        self.pointcloud_pub.publish(cloud_msg)
        
        # 发布IMU数据
        imu_msg = self.create_imu_msg()
        self.imu_pub.publish(imu_msg)
        
        # 发布里程计数据
        odom_msg = self.create_odom_msg()
        self.odom_pub.publish(odom_msg)
        
        # 发布TF转换
        self.publish_tf()

if __name__ == '__main__':
    try:
        simulator = PointLIOSimulator()
        rospy.spin()
    except rospy.ROSInterruptException:
        pass