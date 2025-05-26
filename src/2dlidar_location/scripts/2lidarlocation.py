#!/usr/bin/env python3
# coding=utf-8

import rospy
import math
import tf
import numpy as np
from tf.transformations import euler_from_quaternion, quaternion_from_euler
from sensor_msgs.msg import Imu, LaserScan
from geometry_msgs.msg import PoseStamped, TransformStamped
import tf2_ros

# 全局变量定义
current_angle = 0  # 当前机器人角度，认定顺时针为正方向
has_origin = False  # 是否有初始位置
origin_yaw = 0
last_position = [] #用于记录上一次的位置
target_angles = [0, 90, 180, -90]  # 后、左、前、右 （倒置后）

# 初次检测相关参数
initial_detection_time = 5  # 初次检测时间（秒）
initial_detection_samples = 10  # 初次检测采样次数
is_initial_detection_complete = False  # 初次检测是否完成

# 防遮挡检测相关参数
angle_threshold = 5  # 角度扩展阈值
max_expand_angle = 45  # 最大扩展角度
premited_distance = 0.3  # 两次检测的距离阈值
last_distances = {"lidar1": [float('inf')] * 4, "lidar2": [float('inf')] * 4}  # 记录上次的距离

# 场地信息
field = {"length": 7.5, "width": 8}  # 场地的长和宽
blankt = {"x":field["width"]/2, "y":field["length"]-(0.6+0.15+0.45/2)} #球框的世界坐标

# 雷达相关配置
lidar1_data = []  # 第一个雷达的原始数据
lidar2_data = []  # 第二个雷达的原始数据
lidar1_params = {"angle_min": 0, "angle_max": 0, "angle_increment": 0.1}
lidar2_params = {"angle_min": 0, "angle_max": 0, "angle_increment": 0.1}

# 雷达到机器人中心的变换关系，认定顺时针为正方向
lidar1_to_base = {  #左雷达 
    "x": -0.210,  # 雷达1相对于机器人中心的x偏移
    "y": -0.262,  # 雷达1相对于机器人中心的y偏移
    "yaw": -45  # 雷达1相对于机器人中心的角度偏移(角度)
}

lidar2_to_base = {  #右雷达
    "x": 0.210,  # 雷达2相对于机器人中心的x偏移
    "y": -0.262,   # 雷达2相对于机器人中心的y偏移
    "yaw": -45  # 雷达2相对于机器人中心的角度偏移(弧度)
}

dis = math.sqrt(lidar1_to_base["x"]**2 + lidar1_to_base["y"]**2)  # 雷达到机器人中心的距离
angle = math.degrees(math.atan2(-lidar1_to_base["x"], -lidar1_to_base["y"]))  # 雷达相对于机器人中心的角度

# 机器人位置
robot_position = {"x": 0.0, "y": 0.0, "yaw": 0.0}

def read_imu(msg: Imu):
    global current_angle, origin_yaw, has_origin

    orientation = msg.orientation
    _, _, yaw = euler_from_quaternion([orientation.x, orientation.y, orientation.z, orientation.w])

    if not has_origin:
        origin_yaw = yaw
        current_angle = 0.0
        has_origin = True
    else:
        # 处理角度回绕问题，保持角度连续性
        delta_yaw = normalize_angle(yaw - origin_yaw)
        current_angle = -math.degrees(delta_yaw)
        robot_position["yaw"] = current_angle  # 存储弧度值

def normalize_angle(angle):
    """将角度归一化到 [-pi, pi]"""
    return math.atan2(math.sin(angle), math.cos(angle))

def lidar1_callback(msg: LaserScan):
    global lidar1_data, lidar1_params
    lidar1_params["angle_min"] = msg.angle_min
    lidar1_params["angle_max"] = msg.angle_max
    lidar1_params["angle_increment"] = msg.angle_increment
    lidar1_data = msg.ranges
    
def lidar2_callback(msg: LaserScan):
    global lidar2_data, lidar2_params
    lidar2_params["angle_min"] = msg.angle_min
    lidar2_params["angle_max"] = msg.angle_max
    lidar2_params["angle_increment"] = msg.angle_increment
    lidar2_data = msg.ranges

def get_angle_index(angle_rad, params):
    """获取角度对应的激光雷达数组索引"""
    index_range = int((params["angle_max"] - params["angle_min"]) / params["angle_increment"])
    if index_range <= 0:
        rospy.logerr("Invalid angle range or increment.")
        return -1
    
    # 确保角度在[-pi, pi]范围内
    angle_rad = normalize_angle(angle_rad)
    
    # 计算索引
    index = int((angle_rad - params["angle_min"]) / params["angle_increment"]) % index_range
    return index

def get_distance_at_angle(angle_deg, lidar_data, params):
    """获取指定角度的距离"""
    angle_rad = math.radians(angle_deg)
    index = get_angle_index(angle_rad, params)
    
    if index >= 0 and index < len(lidar_data):
        return lidar_data[index]
    else:
        return float('inf')

def perform_initial_detection():
    """
    执行初次检测，结果直接存储到last_distances作为后续比较的基准
    """
    global last_distances, is_initial_detection_complete, initial_detection_samples
    
    rospy.loginfo("开始初次检测，请保持机器人静止...")
    
    sample_data = {"lidar1": [[] for _ in range(4)], "lidar2": [[] for _ in range(4)]}
    
    for sample in range(initial_detection_samples):
        rospy.loginfo(f"初次检测采样 {sample + 1}/{initial_detection_samples}")
        
        # 等待新的雷达数据
        rospy.sleep(0.5)
        
        if len(lidar1_data) == 0 or len(lidar2_data) == 0:
            rospy.logwarn("等待雷达数据...")
            continue
        
        # 直接使用已考虑转角后的目标角度进行检测
        origin_angle_left = [angle - lidar1_to_base["yaw"] for angle in target_angles]
        adjusted_angle_left = [(angle - current_angle) % 360 for angle in origin_angle_left]
        origin_angle_right = [angle - lidar2_to_base["yaw"] for angle in target_angles]
        adjusted_angle_right = [(angle - current_angle) % 360 for angle in origin_angle_right]
        
        # 采样各个角度的距离
        for i in range(4):
            # 左雷达
            dist1 = get_distance_at_angle(adjusted_angle_left[i], lidar1_data, lidar1_params)
            if dist1 != float('inf'):
                sample_data["lidar1"][i].append(dist1)
            
            # 右雷达
            dist2 = get_distance_at_angle(adjusted_angle_right[i], lidar2_data, lidar2_params)
            if dist2 != float('inf'):
                sample_data["lidar2"][i].append(dist2)
    
    # 计算平均值并直接存储到last_distances
    angle_names = ['后', '左', '前', '右']
    for i in range(4):
        # 左雷达平均值
        if sample_data["lidar1"][i]:
            data1 = sorted(sample_data["lidar1"][i])
            if len(data1) >= 3:
                data1 = data1[1:-1]  # 去除最大和最小值
            last_distances["lidar1"][i] = sum(data1) / len(data1) if data1 else float('inf')
        else:
            last_distances["lidar1"][i] = float('inf')
            
        # 右雷达平均值
        if sample_data["lidar2"][i]:
            data2 = sorted(sample_data["lidar2"][i])
            if len(data2) >= 3:
                data2 = data2[1:-1]
            last_distances["lidar2"][i] = sum(data2) / len(data2) if data2 else float('inf')
        else:
            last_distances["lidar2"][i] = float('inf')
        
        rospy.loginfo(f"初始{angle_names[i]}方向基准距离 - 左雷达: {last_distances['lidar1'][i]:.3f}m, "
                     f"右雷达: {last_distances['lidar2'][i]:.3f}m")
    
    is_initial_detection_complete = True
    rospy.loginfo("初次检测完成，基准距离已设置为后续比较标准")
    
    return last_distances

def get_distance_with_occlusion_detection(angle_deg, lidar_data, params, last_distance, initial_distance, lidar_name=""):
    """
    带防遮挡检测的距离获取函数
    同时考虑与上次距离和初始基准距离的偏差
    """
    global angle_threshold, max_expand_angle, premited_distance
    
    temp = get_distance_at_angle(angle_deg, lidar_data, params)
    
    # 如果当前值无效，直接返回
    if temp == float('inf'):
        return float('inf')
    
    # 计算与上次距离的偏差（辅助参考）
    minus = abs(temp - last_distance) if last_distance != float('inf') else float('inf')
    
    # 优先考虑与初始基准值的偏差
    reference_distance = initial_distance if initial_distance != float('inf') else last_distance
    
    if minus <= premited_distance:
        # 距离变化在允许范围内，直接返回
        return temp
    else:
        # 距离变化过大，需要进行左右扩展检测
        rospy.loginfo(f"[{lidar_name}] 角度 {angle_deg}° 相对上次: {minus:.3f}m)，开始扩展检测")
        
        offset = 1
        found = False
        
        while not found:
            expand_angle = offset * angle_threshold
            if expand_angle > max_expand_angle:
                rospy.logwarn(f"[{lidar_name}] 角度 {angle_deg}° 扩展超出最大限制，使用原始值")
                return temp
            
            # 向左扩展
            temp_left = get_distance_at_angle(angle_deg - expand_angle, lidar_data, params)
            left_dis = temp_left * math.cos(math.radians(expand_angle))
            minus_left = abs(left_dis - reference_distance) if reference_distance != float('inf') else float('inf')
            
            # 向右扩展
            temp_right = get_distance_at_angle(angle_deg + expand_angle, lidar_data, params)
            right_dis = temp_right * math.cos(math.radians(expand_angle))
            minus_right = abs(right_dis - reference_distance) if reference_distance != float('inf') else float('inf')
            
            # 选择最佳匹配
            if minus_left <= premited_distance and minus_right <= premited_distance:
                # 两边都符合，选择误差更小的
                if minus_left < minus_right:
                    rospy.loginfo(f"[{lidar_name}] 选择左扩展 {angle_deg - expand_angle}°，距离: {left_dis:.3f}m")
                    return left_dis
                else:
                    rospy.loginfo(f"[{lidar_name}] 选择右扩展 {angle_deg + expand_angle}°，距离: {right_dis:.3f}m")
                    return right_dis
            elif minus_left <= premited_distance:
                rospy.loginfo(f"[{lidar_name}] 选择左扩展 {angle_deg - expand_angle}°，距离: {left_dis:.3f}m")
                return left_dis
            elif minus_right <= premited_distance:
                rospy.loginfo(f"[{lidar_name}] 选择右扩展 {angle_deg + expand_angle}°，距离: {right_dis:.3f}m")
                return right_dis
            else:
                offset += 1  

def calculate_robot_position():
    """使用两个雷达数据计算机器人中心位置（集成防遮挡检测）"""
    global robot_position, lidar1_data, lidar2_data, target_angles, last_distances, is_initial_detection_complete

    if len(lidar1_data) == 0 or len(lidar2_data) == 0:
        return
    
    if not is_initial_detection_complete:
        return
    
    # 调整角度以考虑机器人当前朝向    
    origin_angle_left = [angle - lidar1_to_base["yaw"] for angle in target_angles]
    adjusted_angle_left = [(angle - current_angle) % 360 for angle in origin_angle_left]
    origin_angle_right = [angle - lidar2_to_base["yaw"] for angle in target_angles]
    adjusted_angle_right = [(angle - current_angle) % 360 for angle in origin_angle_right]
    
    # 使用防遮挡检测获取距离数据
    lidar1_distances = []
    lidar2_distances = []
    
    for i, angle in enumerate(target_angles):
        # 左雷达
        dist1 = get_distance_with_occlusion_detection(
            adjusted_angle_left[i], lidar1_data, lidar1_params, 
            last_distances["lidar1"][i], "LeftLidar"
        )
        lidar1_distances.append(dist1)
        last_distances["lidar1"][i] = dist1  # 更新为当前值，作为下次的参考
        
        # 右雷达
        dist2 = get_distance_with_occlusion_detection(
            adjusted_angle_right[i], lidar2_data, lidar2_params, 
            last_distances["lidar2"][i], "RightLidar"
        )
        lidar2_distances.append(dist2)
        last_distances["lidar2"][i] = dist2  # 更新为当前值，作为下次的参考
    
    # 计算左雷达（左侧和后方）与机器人中心的x坐标
    delta_x_lld = dis * math.sin(math.radians(angle + current_angle))
    direct_x_lld = lidar1_distances[1]  # 左侧距离
    robot_x_lld = direct_x_lld + delta_x_lld

    # 计算右雷达（右侧和后方）与机器人中心的x坐标
    delta_x_rld = dis * math.sin(math.radians(angle - current_angle))
    direct_x_rld = lidar2_distances[3]  # 右侧距离
    robot_x_rld = direct_x_rld + delta_x_rld

    # 计算左雷达后方与机器人中心的y坐标
    delta_y_lld = dis * math.cos(math.radians(angle + current_angle))
    direct_y_lld = lidar1_distances[0]  # 后方距离
    robot_y_lld = direct_y_lld + delta_y_lld

    # 计算右雷达后方与机器人中心的y坐标
    delta_y_rld = dis * math.cos(math.radians(angle - current_angle))
    direct_y_rld = lidar2_distances[0]  # 后方距离
    robot_y_rld = direct_y_rld + delta_y_rld

    print(f"[角度] current_angle: {current_angle:.2f}°， angle: {angle:.2f}°")
    print(f"[左雷达] direct_x_lld: {direct_x_lld:.5f}, delta_x_lld: {delta_x_lld:.5f}, robot_x_lld: {robot_x_lld:.5f}")
    print(f"[右雷达] direct_x_rld: {direct_x_rld:.5f}, delta_x_rld: {delta_x_rld:.5f}, robot_x_rld: {robot_x_rld:.5f}")
    print(f"[左雷达] direct_y_lld: {direct_y_lld:.5f}, delta_y_lld: {delta_y_lld:.5f}, robot_y_lld: {robot_y_lld:.5f}")
    print(f"[右雷达] direct_y_rld: {direct_y_rld:.5f}, delta_y_rld: {delta_y_rld:.5f}, robot_y_rld: {robot_y_rld:.5f}")

    # 计算车辆转角与车辆坐标
    # abosolute_left_lidar_x = robot_x_lld
    # abosolute_left_lidar_y = robot_y_lld
    # abosolute_left_distance = math.sqrt((blankt["x"]-abosolute_left_lidar_x)**2+(blankt["y"]-abosolute_left_lidar_y)**2)
    # turn_angle_left = math.atan2((blankt["x"]-abosolute_left_lidar_x),(blankt["y"]-abosolute_left_lidar_y))
    # print(f"[左雷达绝对] turn_angle_left: {turn_angle_left:.5f}, abosolute_left_lidar_x: {abosolute_left_lidar_x:.5f}, robot_y_rld: {abosolute_left_lidar_y:.5f}, abosolute_left_distance:{abosolute_left_distance:.5f}")
    
    # abosolute_right_lidar_x = field["width"] - robot_x_rld
    # abosolute_right_lidar_y = robot_y_rld
    # abosolute_right_distance = math.sqrt((blankt["x"]-abosolute_right_lidar_x)**2+(blankt["y"]-abosolute_right_lidar_y)**2)
    # turn_angle_right = math.atan2((blankt["x"]-abosolute_right_lidar_x),(blankt["y"]-abosolute_right_lidar_y))
    # print(f"[右雷达绝对] turn_angle_right: {turn_angle_right:.5f}, abosolute_right_lidar_x: {abosolute_right_lidar_x:.5f}, abosolute_right_lidar_y: {abosolute_right_lidar_y:.5f}, abosolute_right_distance:{abosolute_right_distance:.5f}")

def publish_tf():
    """发布TF树"""
    if not is_initial_detection_complete:
        return
        
    br = tf2_ros.TransformBroadcaster()
    
    # 发布 base_link -> lidar1 变换
    t1 = TransformStamped()
    t1.header.stamp = rospy.Time.now()
    t1.header.frame_id = "base_link"
    t1.child_frame_id = "lidar1"
    t1.transform.translation.x = lidar1_to_base["x"]
    t1.transform.translation.y = lidar1_to_base["y"]
    t1.transform.translation.z = 0.0
    q1 = quaternion_from_euler(0, 0, math.radians(lidar1_to_base["yaw"]))
    t1.transform.rotation.x = q1[0]
    t1.transform.rotation.y = q1[1]
    t1.transform.rotation.z = q1[2]
    t1.transform.rotation.w = q1[3]
    br.sendTransform(t1)
    
    # 发布 base_link -> lidar2 变换
    t2 = TransformStamped()
    t2.header.stamp = rospy.Time.now()
    t2.header.frame_id = "base_link"
    t2.child_frame_id = "lidar2"
    t2.transform.translation.x = lidar2_to_base["x"]
    t2.transform.translation.y = lidar2_to_base["y"]
    t2.transform.translation.z = 0.0
    q2 = quaternion_from_euler(0, 0, math.radians(lidar2_to_base["yaw"]))
    t2.transform.rotation.x = q2[0]
    t2.transform.rotation.y = q2[1]
    t2.transform.rotation.z = q2[2]
    t2.transform.rotation.w = q2[3]
    br.sendTransform(t2)
    
    # 发布 odom -> base_link 变换
    t3 = TransformStamped()
    t3.header.stamp = rospy.Time.now()
    t3.header.frame_id = "odom"
    t3.child_frame_id = "base_link"
    t3.transform.translation.x = robot_position["x"]
    t3.transform.translation.y = robot_position["y"]
    t3.transform.translation.z = 0.0
    q3 = quaternion_from_euler(0, 0, math.radians(robot_position["yaw"]))
    t3.transform.rotation.x = q3[0]
    t3.transform.rotation.y = q3[1]
    t3.transform.rotation.z = q3[2]
    t3.transform.rotation.w = q3[3]
    br.sendTransform(t3)

def main():
    rospy.init_node('dual_lidar_localization', anonymous=True)
    
    # 订阅传感器话题
    rospy.Subscriber('/imu', Imu, read_imu)
    rospy.Subscriber('/LeftLidar/scan', LaserScan, lidar1_callback)
    rospy.Subscriber('/RightLidar/scan', LaserScan, lidar2_callback)
    
    rate = rospy.Rate(2)  # 2Hz
    
    rospy.loginfo("等待接收激光雷达数据...")
    
    while (len(lidar1_data) == 0 or len(lidar2_data) == 0) and not rospy.is_shutdown():
        rospy.sleep(0.1)
    
    rospy.loginfo("已接收到雷达数据...")
    
    rospy.loginfo("等IMU数据稳定...")
    rospy.sleep(2)
    
    perform_initial_detection()
    
    rospy.loginfo("开始定位循环...")
    
    while not rospy.is_shutdown():
        calculate_robot_position()
        publish_tf()
        rate.sleep()

if __name__ == '__main__':
    try:
        main()
    except rospy.ROSInterruptException:
        pass