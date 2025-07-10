#!/usr/bin/env python3

import rospy
import numpy as np
from sensor_msgs.msg import PointCloud2, Imu
from tf.transformations import euler_from_quaternion
import sensor_msgs.point_cloud2 as pc2
import struct

class PointCloudStabilizer:
    def __init__(self):
        rospy.init_node('pointcloud_stabilizer_2d', anonymous=True)
        
        self.current_yaw = 0.0
        self.imu_received = False
        
        # 订阅者和发布者
        self.imu_sub = rospy.Subscriber("/imu", Imu, self.imu_callback)
        self.pc_sub = rospy.Subscriber("/lslidar_point_cloud", PointCloud2, self.pointcloud_callback)
        self.pc_pub = rospy.Publisher("/pointcloud_new", PointCloud2, queue_size=10)
        
        rospy.loginfo("PointCloud Stabilizer initialized")
    
    def get_yaw_from_quaternion(self, quaternion):
        """从四元数获取yaw角"""
        orientation_list = [quaternion.x, quaternion.y, quaternion.z, quaternion.w]
        (roll, pitch, yaw) = euler_from_quaternion(orientation_list)
        return yaw
    
    def imu_callback(self, msg):
        """IMU数据回调函数"""
        self.current_yaw = self.get_yaw_from_quaternion(msg.orientation)
        self.imu_received = True
    
    def pointcloud_callback(self, msg):
        """点云数据回调函数"""
        if not self.imu_received:
            rospy.logwarn("Waiting for IMU data...")
            return
        
        # 创建输出点云消息
        output_cloud = PointCloud2()
        output_cloud.header = msg.header
        output_cloud.header.stamp = rospy.Time.now()
        output_cloud.height = msg.height
        output_cloud.width = msg.width
        output_cloud.fields = msg.fields
        output_cloud.is_bigendian = msg.is_bigendian
        output_cloud.point_step = msg.point_step
        output_cloud.row_step = msg.row_step
        output_cloud.is_dense = msg.is_dense
        
        # 解析点云数据
        points = []
        for point in pc2.read_points(msg, field_names=("x", "y", "z"), skip_nans=True):
            x, y, z = point
            
            # 应用反向2D旋转
            cos_yaw = np.cos(-self.current_yaw)
            sin_yaw = np.sin(-self.current_yaw)
            
            x_rotated = x * cos_yaw - y * sin_yaw
            y_rotated = x * sin_yaw + y * cos_yaw
            
            points.append([x_rotated, y_rotated, z])
        
        # 重新打包点云数据
        output_cloud.data = self.pack_pointcloud_data(points, msg)
        
        # 发布校正后的点云
        self.pc_pub.publish(output_cloud)
    
    def pack_pointcloud_data(self, points, original_msg):
        """将点数据重新打包为PointCloud2格式"""
        buffer = bytearray()
        
        for point in points:
            # 假设点云格式为 x, y, z (float32)
            buffer.extend(struct.pack('fff', point[0], point[1], point[2]))
            
            # 如果原始消息有额外字段（如强度、颜色等），需要保持
            if original_msg.point_step > 12:  # 12 = 3 * sizeof(float)
                # 这里需要根据具体的点云格式进行调整
                # 暂时用零填充额外字段
                buffer.extend(b'\x00' * (original_msg.point_step - 12))
        
        return bytes(buffer)









def main():
    try:
        stabilizer = PointCloudStabilizer()
        rospy.spin()
    except rospy.ROSInterruptException:
        pass

if __name__ == '__main__':
    main()