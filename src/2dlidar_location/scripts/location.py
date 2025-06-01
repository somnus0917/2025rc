#!/usr/bin/env python3
# coding=utf-8

import rospy
import math
import tf
from tf.transformations import euler_from_quaternion, quaternion_from_euler
from sensor_msgs.msg import Imu, LaserScan

last_loc = []  # 上一个位置，分别是leftx, lefty, rightx, righty
current_loc = []  # 当前的位置
current_angle = 0  # 当前的角度
detect_time = 2  # 检测时间
output_loc = []  # 输出的位置
raw_laser_data = []  # 原始的激光雷达数据
origin_point_angle = [
    0,
    90,
    180,
    -90,
]  # 初始的点云角度。分别对应FRONT, LEFT, BACK, RIGHT
origin_point_angle = [
    0,
    90,
    180,
    -90,
]  # 初始的点云角度。分别对应FRONT, LEFT, BACK, RIGHT

angle_threshold = 5
max_expand_angle = 30  # 最大扩展角度
premited_distance = 0.2  # 两次检测的距离阈值
angle_min, angle_max, angle_increment = 0, 0, 0.1  # 激光雷达的角度范围和增量
has_origin = False  # 是否有初始位置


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
        # 处理角度回绕问题，保持角度连续性
        delta_yaw = normalize_angle(yaw - origin_yaw)
        current_angle = math.degrees(delta_yaw)


def normalize_angle(angle):
    """将角度归一化到 [-pi, pi]"""
    return math.atan2(math.sin(angle), math.cos(angle))


def read_target_angle(angle):
    global angle_min, angle_increment, raw_laser_data
    rad = math.radians(angle)
    index_range = int((angle_max - angle_min) / angle_increment)
    if index_range <= 0:
        rospy.logerr("Invalid angle range or increment.")
        return float("inf")
    index = int((rad - angle_min) / angle_increment) % index_range
    angle_index_range = len(raw_laser_data)
    print(
        f"angle:{angle},index:{index},index_range:{index_range},angle_range:{angle_index_range}"
    )
    return raw_laser_data[index] if 0 <= index < len(raw_laser_data) else float("inf")


def record_first_location(target_angle):
    """
    暂时没加上初次算平均值，而是直接选择5秒后的最后一个值，之所以这么设计是为了防止初始位置信息不稳定。
    """
    global raw_laser_data, detect_time
    latest_distance = []
    for second in range(detect_time):
        distances = []
        try:
            for angle in target_angle:
                dist = read_target_angle(angle)
                distances.append(dist)
        except Exception as e:
            rospy.logwarn(f"读取激光数据失败: {e}")
            distances = [0] * len(target_angle)  # 如果读取失败，使用0填充

        print(f"第{second}秒内测量距离：")
        print(
            f"前方{target_angle[0]}= {distances[0]},左方{target_angle[1]}= {distances[1]},"
        )
        print(
            f"后方{target_angle[2]}= {distances[2]},右方{target_angle[3]}= {distances[3]}"
        )
        latest_distance = distances
        rospy.sleep(1)  # 等待1秒钟，模拟检测时间

    return latest_distance


def laser_callback(msg: LaserScan):
    global raw_laser_data, angle_min, angle_max, angle_increment
    angle_min, angle_max, angle_increment = (
        msg.angle_min,
        msg.angle_max,
        msg.angle_increment,
    )
    raw_laser_data = msg.ranges
    angle_increment = msg.angle_increment


def record_current_location(target_angle):
    """
    更新当前位置，动态左右扩展直到找到满足条件的距离
    加入最大扩展角度限制，防止死循环
    输出的distance是一个列表，分别对应FRONT, LEFT, BACK, RIGHT
    """
    global last_loc, current_loc, premited_distance, angle_threshold, max_expand_angle
    distance = []
    for idx, angle in enumerate(target_angle):
        temp = read_target_angle(angle)
        if temp == float("inf") and last_loc[idx] == float("inf"):
            distance.append(float("inf"))  # 如果当前和上次都是无效值，则记录为无效
            continue  # 如果当前和上次都是无效值，则跳过
        minus = abs(temp - last_loc[idx])
        print(f"角度:{angle},差值:{minus}")
        if minus <= premited_distance:
            # 直接记录
            distance.append(temp)
        else:
            # 超过阈值，需要左右扩展
            offset = 1  # 初始偏移倍数
            found = False
            while not found:
                expand_angle = offset * angle_threshold
                if expand_angle > max_expand_angle:
                    print(f"警告: 初始目标角度 {angle} 扩展超出最大限制，使用初始值")
                    distance.append(temp)  # 用最初的temp，即便误差大
                    break

                # 向左偏移
                temp_left = read_target_angle(angle - expand_angle)
                left_dis = temp_left * math.cos(math.radians(expand_angle))
                minus_left = abs(left_dis - last_loc[idx])

                # 向右偏移
                temp_right = read_target_angle(angle + expand_angle)
                right_dis = temp_right * math.cos(math.radians(expand_angle))
                minus_right = abs(right_dis - last_loc[idx])

                # print(f"ex_angel={expand_angle},angle-={angle-expand_angle},temp-={temp_left},distance={minus_left},angle+={angle+expand_angle},temp+={temp_right},distance={minus_right}")

                # 判断左右哪个符合条件
                # 如果两边都符合情况。
                if minus_left <= premited_distance and minus_right <= premited_distance:
                    # 选择相对小的
                    if minus_left < minus_right:
                        distance.append(left_dis)
                    else:
                        distance.append(right_dis)
                    found = True
                elif (
                    minus_left > premited_distance and minus_right <= premited_distance
                ):
                    distance.append(right_dis)
                    found = True
                elif (
                    minus_left <= premited_distance and minus_right > premited_distance
                ):
                    distance.append(left_dis)
                    found = True
                else:
                    offset += 1  # 没找到，继续扩大偏移

    current_loc = distance


def periodic_check():
    """
    定时检查当前获取的位置信息是否正确，待完成，感觉不一定有必要
    """
    pass


def main():
    global last_loc, current_loc, output_loc
    rospy.init_node("location_node", anonymous=True)
    rospy.Subscriber("/imu", Imu, read_imu)  # imu回调函数
    rospy.Subscriber("/scan", LaserScan, laser_callback)
    # 等待接收到第一个激光雷达数据
    rospy.loginfo("等待接收激光雷达数据...")
    while len(raw_laser_data) == 0 and not rospy.is_shutdown():
        rospy.sleep(0.1)
    rospy.loginfo(
        f"已接收激光雷达数据，angle_min: {angle_min}, angle_max: {angle_max}, angle_increment: {angle_increment}"
    )

    last_loc = record_first_location(origin_point_angle)
    while not rospy.is_shutdown():
        # 角度偏移
        nenew_point_angle = [x - current_angle for x in origin_point_angle]
        nenew_point_angle = [x - current_angle for x in origin_point_angle]
        record_current_location(nenew_point_angle)
        print(f"当前小车的角度: {current_angle}")
        print(
            f"初始目标角度: {origin_point_angle},考虑小车自身角度后的目标角度: {nenew_point_angle}"
        )
        print(f"上一次的位置: {last_loc}")
        print(f"这一次的位置: {current_loc}")
        last_loc = current_loc
        rospy.sleep(1)  # 控制输出频率


if __name__ == "__main__":
    try:
        main()
    except rospy.ROSInterruptException:
        pass
