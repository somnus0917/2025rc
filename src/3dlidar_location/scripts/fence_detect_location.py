#!/usr/bin/env python
import rospy
import numpy as np
from sensor_msgs.msg import PointCloud2
import sensor_msgs.point_cloud2 as pc2
from visualization_msgs.msg import Marker, MarkerArray
from geometry_msgs.msg import Point
from sklearn.cluster import DBSCAN
from sklearn import linear_model
from std_msgs.msg import Header

class FenceDetector:
    def __init__(self):
        rospy.init_node('fence_detector')
        
        # 订阅点云数据
        self.pc_sub = rospy.Subscriber('/livox/lidar', PointCloud2, self.pointcloud_callback)
        
        # 发布可视化标记
        self.fence_marker_pub = rospy.Publisher('/fence_markers', MarkerArray, queue_size=10)
        self.distance_marker_pub = rospy.Publisher('/distance_markers', MarkerArray, queue_size=10)
        
        # 发布提取的围栏点云用于可视化（使用PointCloud2而非pcl）
        self.fence_cloud_pub = rospy.Publisher('/fence_points', PointCloud2, queue_size=10)
        
        # 围栏参数
        self.min_fence_length = 2.0  # 最小判定为围栏的直线长度
        self.fence_height = 0.2      # 围栏高度
        
        # 雷达位置(假设雷达在坐标系原点)
        self.radar_position = np.array([0.0, 0.0, 0.0])
        
        rospy.loginfo("Fence detector initialized")
    
    def pointcloud_callback(self, data):
        # 转换点云数据为numpy数组
        points = []
        for p in pc2.read_points(data, field_names=("x", "y", "z"), skip_nans=True):
            points.append(p)
        points = np.array(points)
        
        if len(points) < 10:  # 确保有足够的点
            return
            
        # 提取地面附近的点(考虑雷达倒置)
        fence_candidates = self.extract_fence_candidates(points)
        
        if len(fence_candidates) < 10:
            rospy.logwarn("Not enough fence candidate points")
            return
            
        # 发布提取的围栏候选点云用于调试
        self.publish_point_cloud(fence_candidates, data.header)
        
        # 使用RANSAC提取直线段
        fence_lines = self.extract_fence_lines(fence_candidates)
        
        # 计算到各个围栏的距离
        distances = self.calculate_distances(fence_lines)
        
        # 可视化围栏直线和距离
        self.visualize_results(fence_lines, distances, data.header)
    
    def extract_fence_candidates(self, points):
        """提取可能是围栏的点"""
        # 由于雷达倒置，我们需要根据实际安装情况调整过滤条件
        # 这里假设z轴在一定范围内的点可能是围栏点
        
        # 获取地面高度估计(可以用RANSAC拟合地面平面)
        # 简化版：假设地面z值接近某个值
        z_values = points[:, 2]
        
        # 根据围栏高度范围过滤点
        # 需要根据雷达安装高度调整这个范围
        z_min = -0.3  # 调整这个值
        z_max = 0.0   # 调整这个值
        
        mask = (z_values > z_min) & (z_values < z_max)
        fence_candidates = points[mask]
        
        return fence_candidates
    
    def extract_fence_lines(self, points):
        """使用RANSAC提取直线段"""
        # 我们只关心x-y平面上的投影
        points_2d = points[:, 0:2]
        
        # 使用DBSCAN对点进行聚类
        clustering = DBSCAN(eps=0.3, min_samples=10).fit(points_2d)
        labels = clustering.labels_
        
        # 对每个聚类拟合直线
        fence_lines = []
        unique_labels = set(labels)
        
        for label in unique_labels:
            if label == -1:  # 跳过噪声点
                continue
                
            # 获取当前聚类的点
            cluster_points = points_2d[labels == label]
            
            if len(cluster_points) < 10:
                continue
                
            # 使用RANSAC拟合直线
            ransac = linear_model.RANSACRegressor()
            
            # 分离x和y坐标
            x = cluster_points[:, 0].reshape(-1, 1)
            y = cluster_points[:, 1]
            
            try:
                # 尝试拟合 y = ax + b 模型
                ransac.fit(x, y)
                slope = ransac.estimator_.coef_[0]
                intercept = ransac.estimator_.intercept_
                
                # 计算直线起点和终点
                x_min = np.min(cluster_points[:, 0])
                x_max = np.max(cluster_points[:, 0])
                y_min = slope * x_min + intercept
                y_max = slope * x_max + intercept
                
                line_length = np.sqrt((x_max - x_min)**2 + (y_max - y_min)**2)
                
                # 只保留长度超过阈值的线段，视为围栏
                if line_length > self.min_fence_length:
                    fence_lines.append({
                        'start': np.array([x_min, y_min]),
                        'end': np.array([x_max, y_max]),
                        'length': line_length,
                        'points': cluster_points,
                        'slope': slope,
                        'intercept': intercept
                    })
            except:
                # 如果x方向变化很小，尝试反向拟合 x = ay + b
                try:
                    y = cluster_points[:, 1].reshape(-1, 1)
                    x = cluster_points[:, 0]
                    ransac.fit(y, x)
                    
                    slope_inv = ransac.estimator_.coef_[0]
                    intercept_inv = ransac.estimator_.intercept_
                    
                    y_min = np.min(cluster_points[:, 1])
                    y_max = np.max(cluster_points[:, 1])
                    x_min = slope_inv * y_min + intercept_inv
                    x_max = slope_inv * y_max + intercept_inv
                    
                    line_length = np.sqrt((x_max - x_min)**2 + (y_max - y_min)**2)
                    
                    if line_length > self.min_fence_length:
                        fence_lines.append({
                            'start': np.array([x_min, y_min]),
                            'end': np.array([x_max, y_max]),
                            'length': line_length,
                            'points': cluster_points,
                            'vertical': True
                        })
                except:
                    rospy.logwarn("Failed to fit line for cluster")
        
        return fence_lines
    
    def calculate_distances(self, fence_lines):
        """计算雷达到各围栏的垂直距离"""
        distances = []
        
        for line in fence_lines:
            if 'vertical' in line and line['vertical']:
                # 对于垂直线段，计算x方向距离
                distance = abs(line['start'][0] - self.radar_position[0])
            else:
                # 计算点到直线的距离
                # 直线方程: y = slope*x + intercept
                slope = line['slope']
                intercept = line['intercept']
                
                # 点到直线距离公式: |ax + by + c|/sqrt(a^2 + b^2)
                # 标准形式: ax + by + c = 0, 对应 -slope*x + y - intercept = 0
                a = -slope
                b = 1
                c = -intercept
                
                distance = abs(a*self.radar_position[0] + b*self.radar_position[1] + c) / np.sqrt(a**2 + b**2)
            
            distances.append(distance)
        
        return distances
    
    def visualize_results(self, fence_lines, distances, header):
        """在RViz中可视化围栏线段和距离"""
        # 创建围栏线段标记
        fence_markers = MarkerArray()
        distance_markers = MarkerArray()
        
        for i, (line, distance) in enumerate(zip(fence_lines, distances)):
            # 围栏线段标记
            marker = Marker()
            marker.header = header
            marker.ns = "fence_lines"
            marker.id = i
            marker.type = Marker.LINE_STRIP
            marker.action = Marker.ADD
            marker.pose.orientation.w = 1.0
            marker.scale.x = 0.05  # 线宽
            marker.color.r = 1.0
            marker.color.g = 0.0
            marker.color.b = 0.0
            marker.color.a = 1.0
            
            # 添加线段起点和终点
            start_point = Point()
            start_point.x = line['start'][0]
            start_point.y = line['start'][1]
            start_point.z = 0.0
            
            end_point = Point()
            end_point.x = line['end'][0]
            end_point.y = line['end'][1]
            end_point.z = 0.0
            
            marker.points = [start_point, end_point]
            fence_markers.markers.append(marker)
            
            # 距离文本标记
            text_marker = Marker()
            text_marker.header = header
            text_marker.ns = "distances"
            text_marker.id = i
            text_marker.type = Marker.TEXT_VIEW_FACING
            text_marker.action = Marker.ADD
            
            # 文本位置设在线段中点
            mid_point_x = (line['start'][0] + line['end'][0]) / 2
            mid_point_y = (line['start'][1] + line['end'][1]) / 2
            
            text_marker.pose.position.x = mid_point_x
            text_marker.pose.position.y = mid_point_y
            text_marker.pose.position.z = 0.2  # 稍微高一点显示
            text_marker.pose.orientation.w = 1.0
            
            text_marker.scale.z = 0.2  # 文字大小
            text_marker.color.r = 0.0
            text_marker.color.g = 1.0
            text_marker.color.b = 0.0
            text_marker.color.a = 1.0
            
            # 显示距离信息
            text_marker.text = f"{distance:.2f}m"
            distance_markers.markers.append(text_marker)
        
        # 发布标记消息
        if fence_markers.markers:
            self.fence_marker_pub.publish(fence_markers)
        if distance_markers.markers:
            self.distance_marker_pub.publish(distance_markers)
    
    def publish_point_cloud(self, points, header):
        """使用ROS标准库发布点云数据用于可视化"""
        # 创建一个新的PointCloud2消息
        cloud_msg = PointCloud2()
        cloud_msg.header = header
        
        # 设置点云消息的字段
        cloud_msg.fields = [
            pc2.PointField(name='x', offset=0, datatype=pc2.PointField.FLOAT32, count=1),
            pc2.PointField(name='y', offset=4, datatype=pc2.PointField.FLOAT32, count=1),
            pc2.PointField(name='z', offset=8, datatype=pc2.PointField.FLOAT32, count=1)
        ]
        
        # 设置消息的其他属性
        cloud_msg.height = 1
        cloud_msg.width = len(points)
        cloud_msg.point_step = 12  # 每个点占用的字节数 (3 * 4字节)
        cloud_msg.row_step = cloud_msg.point_step * cloud_msg.width
        cloud_msg.is_dense = True
        
        # 将点云数据添加到消息中
        cloud_msg.data = np.asarray(points, np.float32).tostring()
        
        # 发布点云消息
        self.fence_cloud_pub.publish(cloud_msg)

if __name__ == '__main__':
    try:
        detector = FenceDetector()
        rospy.spin()
    except rospy.ROSInterruptException:
        pass