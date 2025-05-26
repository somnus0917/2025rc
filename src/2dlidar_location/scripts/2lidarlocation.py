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
mode = 0 #定义全局模式 0-初始 1-平转 2-左转 3-右转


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

def calculate_robot_position():
    """使用两个雷达数据计算机器人中心位置"""
    global robot_position, lidar1_data, lidar2_data

    if len(lidar1_data) == 0 or len(lidar2_data) == 0:
        return

    angles = [0, 90, 180, -90]  # 后、左、前、右 （倒置后）
    
    # 调整角度以考虑机器人当前朝向    
    # 从两个雷达获取距离数据
    lidar1_distances = [get_distance_at_angle(angle, lidar1_data, lidar1_params) for angle in angles]
    lidar2_distances = [get_distance_at_angle(angle, lidar2_data, lidar2_params) for angle in angles]
    
    origin_angle_left = [angle - lidar1_to_base["yaw"] for angle in angles]
    adjusted_angle_left = [(angle - current_angle) % 360 for angle in origin_angle_left]
    origin_angle_right = [angle - lidar2_to_base["yaw"] for angle in angles]
    adjusted_angle_right = [(angle - current_angle) % 360 for angle in origin_angle_right]
    # adjusted_angle_left中能用到的只有左方和后方，即index为0和1的角度值
    # adjusted_angle_right中能用的只有后方和右方，即index为0和3的角度值
    #rospy.loginfo(f"Adjusted angles: {origin_adjust_angle}")
    '''
    说明更新:根据转角不同，两个雷达均可获取0-1-3index的角度值
    '''

    """
    简单的计算机器人位置，还没有考虑机器人自身旋转带来的影响。
    要给初始偏移量乘上自身的yaw角的三角函数，还有robot_x和robot_y在不同自身yaw角的时候，计算的公式也会不同。
    """ 
    # 计算左雷达（左侧）与机器人中心的x坐标
    delta_x_lld = dis * math.sin(math.radians(angle + current_angle))
    direct_x_lld = get_distance_at_angle(adjusted_angle_left[1], lidar1_data, lidar1_params)
    robot_x_lld = direct_x_lld + delta_x_lld

    # 计算右雷达（右侧）与机器人中心的x坐标
    delta_x_rld = dis * math.sin(math.radians(angle - current_angle))
    direct_x_rld = get_distance_at_angle(adjusted_angle_right[3], lidar2_data, lidar2_params)
    robot_x_rld = direct_x_rld + delta_x_rld

    # 计算左雷达(后方)与机器人中心的y坐标
    delta_y_lld = dis * math.cos(math.radians(angle + current_angle))
    direct_y_lld = get_distance_at_angle(adjusted_angle_left[0], lidar1_data, lidar1_params)
    robot_y_lld = direct_y_lld + delta_y_lld

    # 计算右雷达(后方)与机器人中心的y坐标
    delta_y_rld = dis * math.cos(math.radians(angle - current_angle))
    direct_y_rld = get_distance_at_angle(adjusted_angle_right[0], lidar2_data, lidar2_params)
    robot_y_rld = direct_y_rld + delta_y_rld

    # 计算左雷达 (右侧)与机器人中心的x坐标
    delta_x_lrd = dis * math.sin(math.radians(angle + current_angle))
    direct_x_lrd = get_distance_at_angle(adjusted_angle_left[3], lidar1_data, lidar1_params)
    robot_x_lrd = direct_x_lrd + delta_x_lrd

    # 计算右雷达 (左侧)与机器人中心的x坐标
    delta_x_rrd = dis * math.sin(math.radians(angle + current_angle))
    direct_x_rrd = get_distance_at_angle(adjusted_angle_right[1], lidar2_data, lidar2_params)
    robot_x_rrd = direct_x_rrd + delta_x_rrd


    print(f"Mode: {mode}")
    print(f"[角度] current_angle: {current_angle:.2f}°， angle: {angle:.2f}°")
    if current_angle>math.pi/6:
        mode = 2
    elif current_angle<-math.pi/6:
        mode = 3
    else:
        mode = 1
    if mode == 1:
        print(f"[左雷达] direct_x_lld: {direct_x_lld:.5f}, delta_x_lld: {delta_x_lld:.5f}, robot_x_lld: {robot_x_lld:.5f}")
        print(f"[右雷达] direct_x_rld: {direct_x_rld:.5f}, delta_x_rld: {delta_x_rld:.5f}, robot_x_rld: {robot_x_rld:.5f}")
        print(f"[左雷达] direct_y_lld: {direct_y_lld:.5f}, delta_y_lld: {delta_y_lld:.5f}, robot_y_lld: {robot_y_lld:.5f}")
        print(f"[右雷达] direct_y_rld: {direct_y_rld:.5f}, delta_y_rld: {delta_y_rld:.5f}, robot_y_rld: {robot_y_rld:.5f}")
        lx = robot_x_lld
        rx = field["width"]-robot_x_rld
        ly = robot_y_lld
        ry = robot_y_rld
    elif mode == 2:
        print(f"[左雷达] direct_x_lld: {direct_x_lld:.5f}, delta_x_lld: {delta_x_lld:.5f}, robot_x_lld: {robot_x_lld:.5f}")
        print(f"[右雷达] direct_x_rrd: {direct_x_rrd:.5f}, delta_x_rrd: {delta_x_rrd:.5f}, robot_x_rrd: {robot_x_rrd:.5f}")
        print(f"[左雷达] direct_y_lld: {direct_y_lld:.5f}, delta_y_lld: {delta_y_lld:.5f}, robot_y_lld: {robot_y_lld:.5f}")
        print(f"[右雷达] direct_y_rld: {direct_y_rld:.5f}, delta_y_rld: {delta_y_rld:.5f}, robot_y_rld: {robot_y_rld:.5f}")
        lx = robot_x_lld
        rx = robot_x_rrd
        ly = robot_y_lld
        ry = robot_y_rld
    elif mode == 3:
        print(f"[左雷达] direct_x_lrd: {direct_x_lrd:.5f}, delta_x_lrd: {delta_x_lrd:.5f}, robot_x_lrd: {robot_x_lrd:.5f}")
        print(f"[右雷达] direct_x_rld: {direct_x_rld:.5f}, delta_x_rld: {delta_x_rld:.5f}, robot_x_rld: {robot_x_rld:.5f}")
        print(f"[左雷达] direct_y_lld: {direct_y_lld:.5f}, delta_y_lld: {delta_y_lld:.5f}, robot_y_lld: {robot_y_lld:.5f}")
        print(f"[右雷达] direct_y_rld: {direct_y_rld:.5f}, delta_y_rld: {delta_y_rld:.5f}, robot_y_rld: {robot_y_rld:.5f}")
        lx = field["width"]-robot_x_lrd
        rx = field["width"]-robot_x_rld
        ly = robot_y_lld
        ry = robot_y_rld

    # 计算车辆转角与车辆坐标
    #左雷达结果
    #turn_angle_left = math.atan2((blankt["x"]-robot_x_lld),(blankt["y"]-robot_y_lld))  
    abosolute_left_lidar_x = lx
    abosolute_left_lidar_y = ly
    abosolute_left_distance = math.sqrt((blankt["x"]-abosolute_left_lidar_x)**2+(blankt["y"]-abosolute_left_lidar_y)**2)
    turn_angle_left = math.atan2((blankt["x"]-abosolute_left_lidar_x),(blankt["y"]-abosolute_left_lidar_y))
    print(f"[左雷达绝对] turn_angle_left: {turn_angle_left:.5f}, abosolute_left_lidar_x: {abosolute_left_lidar_x:.5f}, abosolute_left_lidar_y: {abosolute_left_lidar_y:.5f}, abosolute_left_distance:{abosolute_left_distance:.5f}")
    
    abosolute_right_lidar_x = rx
    abosolute_right_lidar_y = ry
    abosolute_right_distance = math.sqrt((blankt["x"]-abosolute_right_lidar_x)**2+(blankt["y"]-abosolute_right_lidar_y)**2)
    turn_angle_right = math.atan2((blankt["x"]-abosolute_right_lidar_x),(blankt["y"]-abosolute_right_lidar_y))
    print(f"[右雷达绝对] turn_angle_right: {turn_angle_right:.5f}, abosolute_right_lidar_x: {abosolute_right_lidar_x:.5f}, abosolute_right_lidar_y: {abosolute_right_lidar_y:.5f}, abosolute_right_distance:{abosolute_right_distance:.5f}")


    #     robot_x = field["length"] - get_distance_at_angle(adjusted_angle_right[1],lidar2_data,lidar2_params) + dis * math.sin(math.radians(current_angle + angle))
    
    # if -90 <= current_angle < 90:
    #     robot_y = get_distance_at_angle(adjusted_angle_left[0],lidar1_data,lidar1_params) + dis * math.cos(math.radians(current_angle + angle))
    # else:
    #     robot_y = field["width"] - get_distance_at_angle(adjusted_angle_right[0],lidar2_data,lidar2_params) + dis * math.cos(math.radians(current_angle + angle))
    # rospy.loginfo(f"robot_x:{robot_x}, robot_y: {robot_y}")
    

    #rospy.loginfo(f"LeftLidar distances: {lidar1_distances}")
#     rospy.loginfo(
#     "RLd: {:>8.2f} {:>8.2f} {:>8.2f} {:>8.2f}".format(
#         *lidar2_distances
#     )
# )
    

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
    q1 = quaternion_from_euler(0, 0, lidar1_to_base["yaw"])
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
    q2 = quaternion_from_euler(0, 0, lidar2_to_base["yaw"])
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
    q3 = quaternion_from_euler(0, 0, robot_position["yaw"])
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
    
    rate = rospy.Rate(5)  # 10Hz
    
    rospy.loginfo("等待接收激光雷达数据...")
    
    # 等待接收到雷达数据
    while (len(lidar1_data) == 0 or len(lidar2_data) == 0) and not rospy.is_shutdown():
        rospy.sleep(0.1)
    
    rospy.loginfo("已接收到雷达数据，开始定位...")
    
    while not rospy.is_shutdown():
        calculate_robot_position()
        publish_tf()
        rate.sleep()

if __name__ == '__main__':
    try:
        main()
    except rospy.ROSInterruptException:
        pass