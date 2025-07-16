#!/usr/bin/env python
import rospy
import numpy as np
import open3d as o3d
from sensor_msgs.msg import PointCloud2
import sensor_msgs.point_cloud2 as pc2
from std_msgs.msg import Header
from visualization_msgs.msg import Marker
from geometry_msgs.msg import Point
from collections import deque

pub_cloud = None
pub_marker = None
pointcloud_buffer = deque(maxlen=50)


def pointcloud2_to_open3d(pcl_msg):
    points_list = []
    for point in pc2.read_points(pcl_msg, skip_nans=True):
        points_list.append([point[0], point[1], point[2]])
    if not points_list:
        return None
    xyz = np.array(points_list)
    pcd = o3d.geometry.PointCloud()
    pcd.points = o3d.utility.Vector3dVector(xyz)
    return pcd


def open3d_to_pointcloud2(pcd, frame_id):
    points = np.asarray(pcd.points)
    header = Header()
    header.stamp = rospy.Time.now()
    header.frame_id = frame_id
    return pc2.create_cloud_xyz32(header, points)


def crop_pointcloud(pcd, min_bound, max_bound):
    aabb = o3d.geometry.AxisAlignedBoundingBox(min_bound=min_bound, max_bound=max_bound)
    return pcd.crop(aabb)


def merge_pointclouds(pcd_list):
    merged = o3d.geometry.PointCloud()
    for p in pcd_list:
        merged += p
    return merged.voxel_down_sample(voxel_size=0.01)


def publish_basket_marker(x, y, z, frame_id):
    """发布篮筐位置的竖直线和水平线标记"""
    global pub_marker
    
    # 清除之前的marker
    clear_marker = Marker()
    clear_marker.header.frame_id = frame_id
    clear_marker.header.stamp = rospy.Time.now()
    clear_marker.ns = "basket_lines"
    clear_marker.action = Marker.DELETEALL
    pub_marker.publish(clear_marker)
    
    rospy.sleep(0.01)  # 短暂延迟确保清除成功
    
    # 竖直线 (沿z轴)
    vertical_line = Marker()
    vertical_line.header.frame_id = frame_id
    vertical_line.header.stamp = rospy.Time.now()
    vertical_line.ns = "basket_lines"
    vertical_line.id = 0
    vertical_line.type = Marker.LINE_STRIP
    vertical_line.action = Marker.ADD
    
    # 竖直线的两个端点
    bottom_point = Point()
    bottom_point.x = x
    bottom_point.y = y
    bottom_point.z = z - 1.0  # 向下延伸1米
    vertical_line.points.append(bottom_point)
    
    top_point = Point()
    top_point.x = x
    top_point.y = y
    top_point.z = z + 1.0  # 向上延伸1米
    vertical_line.points.append(top_point)
    
    vertical_line.scale.x = 0.05  # 线宽
    vertical_line.color.r = 1.0
    vertical_line.color.g = 0.0
    vertical_line.color.b = 0.0
    vertical_line.color.a = 1.0
    
    pub_marker.publish(vertical_line)
    rospy.sleep(0.01)
    
    # 水平线 (沿x轴)
    horizontal_line = Marker()
    horizontal_line.header.frame_id = frame_id
    horizontal_line.header.stamp = rospy.Time.now()
    horizontal_line.ns = "basket_lines"
    horizontal_line.id = 1
    horizontal_line.type = Marker.LINE_STRIP
    horizontal_line.action = Marker.ADD
    
    # 水平线的两个端点
    left_point = Point()
    left_point.x = x - 1.0  # 向左延伸1米
    left_point.y = y
    left_point.z = z
    horizontal_line.points.append(left_point)
    
    right_point = Point()
    right_point.x = x + 1.0  # 向右延伸1米
    right_point.y = y
    right_point.z = z
    horizontal_line.points.append(right_point)
    
    horizontal_line.scale.x = 0.05  # 线宽
    horizontal_line.color.r = 0.0
    horizontal_line.color.g = 1.0
    horizontal_line.color.b = 0.0
    horizontal_line.color.a = 1.0
    
    pub_marker.publish(horizontal_line)
    rospy.sleep(0.01)
    
    # 篮筐位置点
    basket_point = Marker()
    basket_point.header.frame_id = frame_id
    basket_point.header.stamp = rospy.Time.now()
    basket_point.ns = "basket_lines"
    basket_point.id = 2
    basket_point.type = Marker.SPHERE
    basket_point.action = Marker.ADD
    basket_point.pose.position.x = x
    basket_point.pose.position.y = y
    basket_point.pose.position.z = z
    basket_point.pose.orientation.w = 1.0
    
    basket_point.scale.x = 0.1
    basket_point.scale.y = 0.1
    basket_point.scale.z = 0.1
    basket_point.color.r = 0.0
    basket_point.color.g = 0.0
    basket_point.color.b = 1.0
    basket_point.color.a = 1.0
    
    pub_marker.publish(basket_point)


def callback(msg):
    global pointcloud_buffer

    pcd = pointcloud2_to_open3d(msg)
    if pcd is None:
        rospy.logwarn("Empty point cloud received")
        return

    pointcloud_buffer.append(pcd)
    if len(pointcloud_buffer) < 5:
        return

    merged_pcd = merge_pointclouds(pointcloud_buffer)
    
    # 检查合并后的点云
    merged_points = np.asarray(merged_pcd.points)
    if len(merged_points) == 0:
        rospy.logwarn("Empty merged point cloud")
        return

    # ROI 裁剪
    min_bound = [-0.5, 9, 2]
    max_bound = [2, 10, 4]
    cropped = crop_pointcloud(merged_pcd, min_bound, max_bound)
    
    # 检查裁剪后的点云
    cropped_points = np.asarray(cropped.points)
    if len(cropped_points) == 0:
        rospy.logwarn("Empty cropped point cloud")
        return

    # 发布裁剪点云
    cropped_ros = open3d_to_pointcloud2(cropped, msg.header.frame_id)
    pub_cloud.publish(cropped_ros)

    # 计算篮筐位置
    x_min = np.min(cropped_points[:, 0])
    x_max = np.max(cropped_points[:, 0])
    x_avg = (x_min + x_max) / 2.0
    
    y_min = np.min(cropped_points[:, 1])
    
    z_min = np.min(cropped_points[:, 2])
    z_max = np.max(cropped_points[:, 2])
    z_avg = (z_min + z_max) / 2.0
    
    # 篮筐位置
    basket_x = x_avg
    basket_y = y_min
    basket_z = z_min
    
    # 打印结果
    rospy.loginfo("Basket position: x=%.3f, y=%.3f, z=%.3f", basket_x, basket_y, basket_z)
    
    # 在rviz中标出位置和线条
    publish_basket_marker(basket_x, basket_y, basket_z, msg.header.frame_id)


def listener():
    global pub_cloud, pub_marker
    rospy.init_node("roi_basket_detector", anonymous=True)

    pub_cloud = rospy.Publisher("/cropped_cloud", PointCloud2, queue_size=1)
    pub_marker = rospy.Publisher("/basket_marker", Marker, queue_size=1)

    rospy.Subscriber("/cloud_registered", PointCloud2, callback)
    rospy.spin()


if __name__ == "__main__":
    listener()