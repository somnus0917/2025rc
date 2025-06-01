#!/usr/bin/env python3
import rospy
import math
import numpy as np
from sensor_msgs.msg import LaserScan
from visualization_msgs.msg import Marker, MarkerArray


def is_segment_continuous(segment_points, max_allowed_gap):
    if len(segment_points) < 2:
        # 如果只有一个点或没有点，根据定义可以认为是连续的，或者不满足形成“臂”的条件
        # 在我们的用法中，臂至少包含 p_curr 和 p_prev/p_next，所以至少2个点
        return True
    for k in range(len(segment_points) - 1):
        p1 = np.array(segment_points[k])
        p2 = np.array(segment_points[k + 1])
        if np.linalg.norm(p1 - p2) > max_allowed_gap:
            return False
    return True


def detect_corners(
    scan_data,
    skip_points=15,
    angle_tolerance_deg=15.0,
    min_segment_length=0.2,
    max_valid_range=5.0,
    max_internal_gap_in_arm=0.1,
):  # 臂内最大允许间隙
    ranges = scan_data["ranges"]
    angle_min = scan_data["angle_min"]
    angle_increment = scan_data["angle_increment"]

    cartesian_points = []
    point_original_indices = []

    for i, r in enumerate(ranges):
        if r == math.inf or r <= 0.01 or r > max_valid_range:
            continue

        angle = angle_min + i * angle_increment
        x = r * math.cos(angle)
        y = r * math.sin(angle)
        cartesian_points.append((x, y))
        point_original_indices.append(i)

    num_valid_points = len(cartesian_points)
    if (
        num_valid_points < 2 * skip_points + 1
    ):  # 确保有足够的点形成 p_prev, p_curr, p_next
        # print(f"有效点数量 ({num_valid_points}) 不足以进行拐角检测 (需要至少 {2*skip_points+1} 个点)。")
        return cartesian_points, []

    potential_corners = []

    for i in range(skip_points, num_valid_points - skip_points):
        p_curr = cartesian_points[i]
        # p_prev 和 p_next 用于定义臂的方向和大致长度
        # p_prev_point = cartesian_points[i - skip_points]
        # p_next_point = cartesian_points[i + skip_points]

        # 臂1: 从 cartesian_points[i - skip_points] 到 p_curr
        arm1_segment_points = [
            cartesian_points[k] for k in range(i - skip_points, i + 1)
        ]  # 包括 p_curr
        if not is_segment_continuous(arm1_segment_points, max_internal_gap_in_arm):
            continue  # 臂1不连续，跳过此潜在拐角

        # 臂2: 从 p_curr 到 cartesian_points[i + skip_points]
        arm2_segment_points = [
            cartesian_points[k] for k in range(i, i + skip_points + 1)
        ]  # 包括 p_curr
        if not is_segment_continuous(arm2_segment_points, max_internal_gap_in_arm):
            continue  # 臂2不连续，跳过此潜在拐角

        # 使用Numpy数组进行向量运算
        np_p_curr = np.array(p_curr)
        np_p_prev = np.array(cartesian_points[i - skip_points])  # 这是臂的远端点
        np_p_next = np.array(cartesian_points[i + skip_points])  # 这是另一个臂的远端点

        vec1 = np_p_prev - np_p_curr
        vec2 = np_p_next - np_p_curr

        len_vec1 = np.linalg.norm(vec1)
        len_vec2 = np.linalg.norm(vec2)

        if len_vec1 < min_segment_length or len_vec2 < min_segment_length:
            continue  # 臂的整体长度不足

        dot_product = np.dot(vec1, vec2)
        # 避免除零错误
        if len_vec1 * len_vec2 < 1e-9:  # 防止分母过小
            continue

        cos_angle_val = dot_product / (len_vec1 * len_vec2)
        cos_angle_val = np.clip(cos_angle_val, -1.0, 1.0)

        angle_rad = math.acos(cos_angle_val)
        angle_deg = math.degrees(angle_rad)

        if abs(angle_deg - 90.0) < angle_tolerance_deg:
            potential_corners.append(
                {
                    "coords": p_curr,  # 使用原始tuple格式的坐标
                    "original_scan_index": point_original_indices[i],
                    "angle_deg": angle_deg,
                    "deviation_from_90": abs(angle_deg - 90.0),
                }
            )

    potential_corners.sort(key=lambda c: c["deviation_from_90"])

    return cartesian_points, potential_corners


def apply_nms(sorted_corners, distance_threshold):
    if not sorted_corners:
        return []
    final_corners = []
    final_corners.append(sorted_corners[0])
    for i in range(1, len(sorted_corners)):
        current_corner = sorted_corners[i]
        is_far_enough = True
        for accepted_corner in final_corners:
            dist = np.linalg.norm(
                np.array(current_corner["coords"]) - np.array(accepted_corner["coords"])
            )
            if dist < distance_threshold:
                is_far_enough = False
                break
        if is_far_enough:
            final_corners.append(current_corner)
    return final_corners


class CornerDetectorNode:
    def __init__(self):
        rospy.init_node("corner_detector_node")
        self.visualize = rospy.get_param("~visualize", False)
        self.process_interval = rospy.get_param("~process_interval", 0.5)  # 单位：秒
        self.last_process_time = rospy.Time.now()

        self.sub = rospy.Subscriber(
            "/scan", LaserScan, self.scan_callback, queue_size=1
        )
        self.marker_pub = rospy.Publisher("/corner_markers", MarkerArray, queue_size=10)

        rospy.loginfo("[角点检测] 节点启动，等待雷达数据...")

    def scan_callback(self, scan_msg):
        if (rospy.Time.now() - self.last_process_time).to_sec() < self.process_interval:
            return
        self.last_process_time = rospy.Time.now()

        scan_data = {
            "ranges": scan_msg.ranges,
            "angle_min": scan_msg.angle_min,
            "angle_max": scan_msg.angle_max,
            "angle_increment": scan_msg.angle_increment,
        }

        cartesian_pts, initial_corners = detect_corners(
            scan_data,
            skip_points=15,
            angle_tolerance_deg=12.0,
            min_segment_length=0.25,
            max_valid_range=5.0,
            max_internal_gap_in_arm=0.1,
        )

        final_corners = apply_nms(initial_corners, 0.35)

        if final_corners:
            rospy.loginfo(f"[角点检测] 检测到 {len(final_corners)} 个角点。")
            marker_array = self.generate_marker_array(final_corners, scan_msg.header)
            self.marker_pub.publish(marker_array)

    def generate_marker_array(self, corners, header):
        marker_array = MarkerArray()
        for i, corner in enumerate(corners):
            marker = Marker()
            marker.header = header
            marker.ns = "corner"
            marker.id = i
            marker.type = Marker.SPHERE
            marker.action = Marker.ADD
            marker.pose.position.x = corner["coords"][0]
            marker.pose.position.y = corner["coords"][1]
            marker.pose.position.z = 0.0
            marker.pose.orientation.w = 1.0
            marker.scale.x = 0.1
            marker.scale.y = 0.1
            marker.scale.z = 0.1
            marker.color.r = 1.0
            marker.color.g = 0.0
            marker.color.b = 0.0
            marker.color.a = 1.0
            marker.lifetime = rospy.Duration(0.5)  # 控制刷新频率
            marker_array.markers.append(marker)
        return marker_array

    def run(self):
        rospy.spin()


if __name__ == "__main__":
    try:
        node = CornerDetectorNode()
        node.run()
    except rospy.ROSInterruptException:
        pass
