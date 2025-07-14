#!/usr/bin/env python
import rospy
import numpy as np
import open3d as o3d
from sensor_msgs.msg import PointCloud2
import sensor_msgs.point_cloud2 as pc2
from std_msgs.msg import Header
from visualization_msgs.msg import Marker
from collections import deque

pub_cloud = None
pub_marker = None
pointcloud_buffer = deque(maxlen=5)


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


def publish_plane_marker(coefficients, center, frame_id, marker_id=0):
    a, b, c, d = coefficients
    normal = np.array([a, b, c])
    normal /= np.linalg.norm(normal)

    # 构造 marker
    marker = Marker()
    marker.header.frame_id = frame_id
    marker.header.stamp = rospy.Time.now()
    marker.ns = "plane_marker"
    marker.id = marker_id
    marker.type = Marker.ARROW
    marker.action = Marker.ADD
    marker.pose.position.x = center[0]
    marker.pose.position.y = center[1]
    marker.pose.position.z = center[2]

    # 构造方向
    import tf

    quat = tf.transformations.quaternion_about_axis(0.1, normal)  # 方向略近似
    marker.pose.orientation.x = quat[0]
    marker.pose.orientation.y = quat[1]
    marker.pose.orientation.z = quat[2]
    marker.pose.orientation.w = quat[3]

    marker.scale.x = 0.5  # 箭头长度
    marker.scale.y = 0.05
    marker.scale.z = 0.05
    marker.color.r = 1.0
    marker.color.g = 0.0
    marker.color.b = 0.0
    marker.color.a = 1.0
    pub_marker.publish(marker)


def detect_plane(pcd):
    plane_model, inliers = pcd.segment_plane(
        distance_threshold=0.01, ransac_n=3, num_iterations=1000
    )
    plane = pcd.select_by_index(inliers)
    return plane_model, plane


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

    # ROI 裁剪
    min_bound = [-0.2, -5.75, 1]
    max_bound = [0.2, -2.25, 3]
    cropped = crop_pointcloud(merged_pcd, min_bound, max_bound)

    # 发布裁剪点云
    cropped_ros = open3d_to_pointcloud2(cropped, msg.header.frame_id)
    pub_cloud.publish(cropped_ros)

    # 平面检测
    try:
        plane_model, plane_pcd = detect_plane(cropped)
        center = np.mean(np.asarray(plane_pcd.points), axis=0)
        publish_plane_marker(plane_model, center, msg.header.frame_id)
        rospy.loginfo("Plane detected: %s", plane_model)
    except Exception as e:
        rospy.logwarn("Plane detection failed: %s", str(e))


def listener():
    global pub_cloud, pub_marker
    rospy.init_node("roi_plane_detector", anonymous=True)

    pub_cloud = rospy.Publisher("/cropped_cloud", PointCloud2, queue_size=1)
    pub_marker = rospy.Publisher("/plane_marker", Marker, queue_size=1)

    rospy.Subscriber("/cloud_registered", PointCloud2, callback)
    rospy.spin()


if __name__ == "__main__":
    listener()
