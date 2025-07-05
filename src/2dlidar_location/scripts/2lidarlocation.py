#!/usr/bin/env python3
# coding=utf-8

import rospy
import math
import tf
import numpy as np
import threading
import time
from tf.transformations import euler_from_quaternion, quaternion_from_euler
from sensor_msgs.msg import Imu, LaserScan
from geometry_msgs.msg import TransformStamped
import tf2_ros
from port import SerialPorter

# 全局变量定义
current_angle = 0  # 当前机器人角度，顺时针为正方向
has_origin = False  # 是否有初始角度
origin_yaw = 0
angle2direction = {"后": 0, "左": 90, "前": 180, "右": -90}
target_angles = [0, 90, 180, -90]  # 后、左、前、右
use_max_distance = [False, False, False, False]  # 每个方向是否使用区域最大距离
angle_range = 7  # 角度范围（±degree）用于查找最大距离，总范围为 2*angle_range

alpha = 20  # 雷达刚好被侧边遮挡到的时候的度数
beta = 80  # 雷达刚好被底边遮挡时的度数
# 场地信息
field = {"length": 7.5, "width": 8}  # 场地的长和宽
blankt = {"x": field["width"] / 2, "y": field["length"] - (0.735)}  # 球框的世界坐标
# 雷达相关配置
lidar1_data = []  # 第一个雷达的原始数据
lidar2_data = []  # 第二个雷达的原始数据
lidar1_params = {"angle_min": 0, "angle_max": 0, "angle_increment": 0.1}
lidar2_params = {"angle_min": 0, "angle_max": 0, "angle_increment": 0.1}

# 雷达到机器人中心的变换关系，顺时针为正方向
lidar1_to_base = {  # 左雷达
    "x": -0.210,  # 雷达1相对于机器人中心的x偏移
    "y": -0.262,  # 雷达1相对于机器人中心的y偏移
    "yaw": -51,  # 雷达1相对于机器人中心的角度偏移（度）
}

lidar2_to_base = {  # 右雷达
    "x": 0.210,  # 雷达2相对于机器人中心的x偏移
    "y": -0.262,  # 雷达2相对于机器人中心的y偏移
    "yaw": -45,  # 雷达2相对于机器人中心的角度偏移（度）
}

dis = math.sqrt(
    lidar1_to_base["x"] ** 2 + lidar1_to_base["y"] ** 2
)  # 雷达到机器人中心的距离
angle = math.degrees(
    math.atan2(-lidar1_to_base["x"], -lidar1_to_base["y"])
)  # 雷达相对于机器人中心的角度

# 机器人位置
robot_position = {"x": 0.0, "y": 0.0, "yaw": 0.0}
rl4pos = {
    "ax": 0.0,
    "ay": 0.0,
    "t_yaw": 0.0,
    "r_yaw": 0.0,
}  # 分别表示机器人的绝对坐标，目标yaw角，还需要转动的yaw角。
ll4pos = {"ax": 0.0, "ay": 0.0, "t_yaw": 0.0, "r_yaw": 0.0}

# 多线程相关变量
angle_thread_running = False
angle_lock = threading.Lock()


def read_imu(msg: Imu):
    global current_angle, origin_yaw, has_origin
    orientation = msg.orientation
    _, _, yaw = euler_from_quaternion(
        [orientation.x, orientation.y, orientation.z, orientation.w]
    )

    if not has_origin:
        origin_yaw = yaw
        current_angle = 0.0
        has_origin = True
    else:
        delta_yaw = normalize_angle(yaw - origin_yaw)
        with angle_lock:
            current_angle = -math.degrees(delta_yaw)
        robot_position["yaw"] = current_angle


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
    index_range = int(
        (params["angle_max"] - params["angle_min"]) / params["angle_increment"]
    )
    if index_range <= 0:
        rospy.logerr("Invalid angle range or increment.")
        return -1
    angle_rad = normalize_angle(angle_rad)
    index = (
        int((angle_rad - params["angle_min"]) / params["angle_increment"]) % index_range
    )
    return index


def get_distance_at_angle(angle_deg, lidar_data, params):
    """获取指定角度的距离"""
    angle_rad = math.radians(angle_deg)
    index = get_angle_index(angle_rad, params)
    if index >= 0 and index < len(lidar_data):
        return lidar_data[index]
    return float("inf")


def get_max_distance_in_range(angle_deg, lidar_data, params, range_deg):
    """获取指定角度范围内的最大距离并乘以余弦值"""
    max_distance = float("-inf")
    best_distance = float("inf")  # 用于投影后的距离
    angle_increment = math.degrees(params["angle_increment"])

    # 计算角度范围的索引
    start_angle = angle_deg - range_deg
    end_angle = angle_deg + range_deg
    num_steps = int(2 * range_deg / angle_increment) + 1
    best_angle = start_angle
    for i in range(num_steps):
        current_angle = start_angle + i * angle_increment
        distance = get_distance_at_angle(current_angle, lidar_data, params)
        if distance != float("inf") and distance > max_distance:
            max_distance = distance
            # 计算相对于目标角度的偏移
            offset_angle = current_angle - angle_deg
            # 投影距离 = 实际距离 * cos(偏移角度)
            projected_distance = distance * math.cos(math.radians(offset_angle))
            best_distance = projected_distance
            best_angle = current_angle

    return best_distance if best_distance != float("inf") else float("inf"), best_angle


def angle_sender_thread(port:SerialPorter):
    """高频发送角度数据的线程函数"""
    global angle_thread_running
    
    # 1000Hz 
    sleep_time = 1.0 / 1000.0
    
    while angle_thread_running and not rospy.is_shutdown():
        try:
            with angle_lock:
                current_angle_radian = math.radians(-current_angle)
            
            # 使用 fastsend 发送角度数据
            port.send_data_fast_mode(current_angle_radian)
            
            time.sleep(sleep_time)
        except Exception as e:
            rospy.logerr(f"角度发送线程错误: {e}")
            break


def calculate_robot_position(port: SerialPorter):
    """使用两个雷达数据计算机器人中心位置"""
    global \
        robot_position, \
        lidar1_data, \
        lidar2_data, \
        target_angles, \
        use_max_distance, \
        angle_range, \
        absolute_l_dis, \
        absolute_r_dis, \
        target_yaw_angle_l, \
        target_yaw_angle_r
    status = 0  # 初始默认状态为0
    if len(lidar1_data) == 0 or len(lidar2_data) == 0:
        return
    # 根据机器人的自身角度来选择查找方向，比如，机器人转到屁股朝向左侧时，右雷达会被左侧遮挡，这时候应该转成检测左边然后反解出当前的位置。
    # 当前默认顺时针为正
    # status 0 -> 屁股朝后
    # status 1 -> 屁股朝左后，status 2 -> 屁股朝左前
    # status 3 -> 屁股朝右后，status 4 -> 屁股朝右前
    with angle_lock:
        current_angle_local = current_angle
        
    if -alpha < current_angle_local < alpha:
        status = 0
    elif alpha < current_angle_local < beta:
        status = 1
    elif beta < current_angle_local:
        status = 2
    elif -beta < current_angle_local < -alpha:
        status = 3
    elif current_angle_local < -beta:
        status = 4
    rospy.loginfo(f"当前状态: {status}")
    # 调整角度以考虑机器人当前朝向
    origin_angle_left = [angle - lidar1_to_base["yaw"] for angle in target_angles]
    adjusted_angle_left = [(angle - current_angle_local) % 360 for angle in origin_angle_left]
    origin_angle_right = [angle - lidar2_to_base["yaw"] for angle in target_angles]
    adjusted_angle_right = [
        (angle - current_angle_local) % 360 for angle in origin_angle_right
    ]

    # 获取距离数据
    lidar1_distances = []
    lidar2_distances = []
    angle_names = ["后", "左", "前", "右"]

    for i, a in enumerate(target_angles):
        # 左雷达
        best_angle = adjusted_angle_left[i]
        if use_max_distance[i]:
            dist1, best_angle = get_max_distance_in_range(
                adjusted_angle_left[i], lidar1_data, lidar1_params, angle_range
            )
        else:
            dist1 = get_distance_at_angle(
                adjusted_angle_left[i], lidar1_data, lidar1_params
            )
        lidar1_distances.append(dist1)
        # rospy.loginfo(
        #     f"左雷达 {angle_names[i]} 方向距离: {dist1:.3f}m, 角度: {best_angle:.2f}°"
        # )

        # 右雷达
        best_angle = adjusted_angle_right[i]
        if use_max_distance[i]:
            dist2, best_angle = get_max_distance_in_range(
                adjusted_angle_right[i], lidar2_data, lidar2_params, angle_range
            )
        else:
            dist2 = get_distance_at_angle(
                adjusted_angle_right[i], lidar2_data, lidar2_params
            )
        lidar2_distances.append(dist2)
        # rospy.loginfo(
        #     f"右雷达 {angle_names[i]} 方向距离: {dist2:.3f}m, 角度: {best_angle:.2f}°"
        # )

    delta_x_lld = dis * math.sin(math.radians(angle + current_angle_local))
    delta_x_rld = dis * math.sin(math.radians(angle - current_angle_local))
    delta_y_lld = dis * math.cos(math.radians(angle + current_angle_local))
    delta_y_rld = dis * math.cos(math.radians(angle - current_angle_local))

    if status == 0:
        adjusted_target = [1, 3, 0, 0]  # 0:后, 1:左, 2:前, 3:后
        direct_x_lld = lidar1_distances[adjusted_target[0]]
        direct_x_rld = lidar2_distances[adjusted_target[1]]
        direct_y_lld = lidar1_distances[adjusted_target[2]]
        direct_y_rld = lidar2_distances[adjusted_target[3]]
    elif status == 1:
        adjusted_target = [
            1,
            1,
            0,
            0,
        ]  # 分别对应顺序为：左雷达x，右雷达x，左雷达y，右雷达y
        direct_x_lld = lidar1_distances[adjusted_target[0]]
        direct_x_rld = field["width"] - lidar2_distances[adjusted_target[1]]
        direct_y_lld = lidar1_distances[adjusted_target[2]]
        direct_y_rld = lidar2_distances[adjusted_target[3]]
    elif status == 2:
        adjusted_target = [1, 1, 2, 0]
        direct_x_lld = lidar1_distances[adjusted_target[0]]
        direct_x_rld = field["width"] - lidar2_distances[adjusted_target[1]]
        direct_y_lld = field["length"] - lidar1_distances[adjusted_target[2]]
        direct_y_rld = lidar2_distances[adjusted_target[3]]
    elif status == 3:
        adjusted_target = [3, 1, 0, 0]
        direct_x_lld = field["width"] - lidar1_distances[adjusted_target[0]]
        direct_x_rld = lidar2_distances[adjusted_target[1]]
        direct_y_lld = lidar1_distances[adjusted_target[2]]
        direct_y_rld = lidar2_distances[adjusted_target[3]]
    elif status == 4:
        adjusted_target = [3, 1, 0, 2]
        direct_x_lld = field["width"] - lidar1_distances[adjusted_target[0]]
        direct_x_rld = lidar2_distances[adjusted_target[1]]
        direct_y_lld = lidar1_distances[adjusted_target[2]]
        direct_y_rld = field["length"] - lidar2_distances[adjusted_target[3]]

    # 计算左雷达与机器人中心的x坐标
    robot_x_lld = direct_x_lld + delta_x_lld
    # 计算右雷达与机器人中心的x坐标
    robot_x_rld = direct_x_rld + delta_x_rld
    # 计算左雷达后方与机器人中心的y坐标
    robot_y_lld = direct_y_lld + delta_y_lld
    # 计算右雷达后方与机器人中心的y坐标
    robot_y_rld = direct_y_rld + delta_y_rld

    # 更新机器人位置（取平均值）
    # robot_position["x"] = (robot_x_lld + (field["width"] - robot_x_rld)) / 2
    # robot_position["y"] = (robot_y_lld + robot_y_rld) / 2

    print(f"[角度] current_angle: {current_angle_local:.2f}°， angle: {angle:.2f}°")
    print(
        f"[左雷达] direct_x_lld: {direct_x_lld:.5f}, delta_x_lld: {delta_x_lld:.5f}, robot_x_lld: {robot_x_lld:.5f}"
    )
    print(
        f"[右雷达] direct_x_rld: {direct_x_rld:.5f}, delta_x_rld: {delta_x_rld:.5f}, robot_x_rld: {robot_x_rld:.5f}"
    )
    print(
        f"[左雷达] direct_y_lld: {direct_y_lld:.5f}, delta_y_lld: {delta_y_lld:.5f}, robot_y_lld: {robot_y_lld:.5f}"
    )
    print(
        f"[右雷达] direct_y_rld: {direct_y_rld:.5f}, delta_y_rld: {delta_y_rld:.5f}, robot_y_rld: {robot_y_rld:.5f}"
    )
    # print(f"[机器人位置] x: {robot_position['x']:.5f}, y: {robot_position['y']:.5f}, yaw: {robot_position['yaw']:.2f}°")

    absolute_x_lloc = robot_x_lld
    absolute_x_rloc = field["width"] - robot_x_rld
    absolute_y_lloc = robot_y_lld
    absolute_y_rloc = robot_y_rld

    absolute_l_dis = math.sqrt(
        (blankt["x"] - absolute_x_lloc) ** 2 + (blankt["y"] - absolute_y_lloc) ** 2
    )
    target_yaw_angle_l = math.degrees(
        math.atan2((blankt["x"] - absolute_x_lloc), (blankt["y"] - absolute_y_lloc))
    )
    roll_yaw_angle = target_yaw_angle_l - current_angle_local
    print(
        f"[左雷达绝对]离篮筐距离:{absolute_l_dis:.5f},目标角度:{target_yaw_angle_l:.2f},还需要旋转的角度:{roll_yaw_angle:.2f}"
    )
    print(
        f"[左雷达绝对]绝对坐标x:{absolute_x_lloc:.5f},绝对坐标y:{absolute_y_lloc:.5f}"
    )

    absolute_r_dis = math.sqrt(
        (blankt["x"] - absolute_x_rloc) ** 2 + (blankt["y"] - absolute_y_rloc) ** 2
    )
    target_yaw_angle_r = math.degrees(
        math.atan2((blankt["x"] - absolute_x_rloc), (blankt["y"] - absolute_y_rloc))
    )
    roll_yaw_angle = target_yaw_angle_r - current_angle_local
    print(
        f"[右雷达绝对]离篮筐距离:{absolute_r_dis:.5f},目标角度:{target_yaw_angle_r:.2f},还需要旋转的角度:{roll_yaw_angle:.2f}"
    )
    print(
        f"[右雷达绝对]绝对坐标x:{absolute_x_rloc:.5f},绝对坐标y:{absolute_y_rloc:.5f}"
    )
    # if absolute_r_dis > absolute_l_dis:
    #     print("选择右雷达")
    #     simple_selection_distance = absolute_r_dis
    #     port.send_data([0.0, simple_selection_distance])
    # else:
    #     print("选择左雷达")
    #     simple_selection_distance = absolute_l_dis
    #     port.send_data([1.0, simple_selection_distance])


def publish_tf():
    """发布TF树"""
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
    global absolute_r_dis, absolute_l_dis, target_yaw_angle_r, target_yaw_angle_l
    global angle_thread_running
    
    rospy.init_node("dual_lidar_localization", anonymous=True)

    # 订阅传感器话题
    rospy.Subscriber("/imu", Imu, read_imu)
    rospy.Subscriber("/LeftLidar/scan", LaserScan, lidar1_callback)
    rospy.Subscriber("/RightLidar/scan", LaserScan, lidar2_callback)

    rate = rospy.Rate(10)  # 10Hz

    rospy.loginfo("等待接收激光雷达数据...")
    while (len(lidar1_data) == 0 or len(lidar2_data) == 0) and not rospy.is_shutdown():
        rospy.sleep(0.1)

    rospy.loginfo("已接收到雷达数据...")
    rospy.loginfo("等IMU数据稳定...")
    rospy.sleep(2)

    rospy.loginfo("开始定位循环...")
    port = SerialPorter("/dev/USB0")
    
    # 启动高频角度发送线程
    angle_thread_running = True
    angle_thread = threading.Thread(target=angle_sender_thread, args=(port,))
    angle_thread.daemon = True
    angle_thread.start()
    rospy.loginfo("角度高频发送线程已启动 (1000Hz)")
    
    try:
        while not rospy.is_shutdown():
            calculate_robot_position(port=port)
            
            # 发送距离和目标角度数据 (保持原来的频率)
            target_angle_radian = math.radians(-target_yaw_angle_l)
            data4send = [absolute_l_dis, target_angle_radian]
            port.send_data(data4send)
            print(f"发送数据: 距离={absolute_l_dis:.5f}, 目标角度={target_angle_radian:.5f}")
            
            # publish_tf()
            rate.sleep()
            
    except KeyboardInterrupt:
        rospy.loginfo("接收到中断信号，正在关闭...")
    finally:
        # 停止角度发送线程
        angle_thread_running = False
        if angle_thread.is_alive():
            angle_thread.join(timeout=1.0)
        rospy.loginfo("角度发送线程已停止")


if __name__ == "__main__":
    try:
        main()
    except rospy.ROSInterruptException:
        pass