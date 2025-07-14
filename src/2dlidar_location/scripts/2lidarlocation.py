#!/usr/bin/env python3
# coding=utf-8

import rospy
import math
import tf
import numpy as np
from tf.transformations import euler_from_quaternion, quaternion_from_euler
from sensor_msgs.msg import Imu, LaserScan
from geometry_msgs.msg import TransformStamped
import tf2_ros
from port import SerialPorter


class RobotConfig:
    """机器人配置参数"""

    # 场地信息
    FIELD_LENGTH = 7.5
    FIELD_WIDTH = 8.0
    BASKET_POS = {"x": FIELD_WIDTH / 2, "y": FIELD_LENGTH - 0.925}

    # 雷达遮挡角度阈值
    SIDE_OCCLUSION_ANGLE = 20  # alpha: 雷达被侧边遮挡的角度
    BOTTOM_OCCLUSION_ANGLE = 66  # beta: 雷达被底边遮挡的角度

    # 雷达到机器人中心的变换关系
    LIDAR1_TO_BASE = {"x": -0.210, "y": -0.262, "yaw": -51}  # 左雷达
    LIDAR2_TO_BASE = {"x": 0.210, "y": -0.262, "yaw": -45}  # 右雷达

    # 目标检测方向和角度
    TARGET_DIRECTIONS = {"后": 0, "左": 90, "前": 180, "右": -90}
    TARGET_ANGLES = [0, 90, 180, -90]  # 后、左、前、右
    USE_MAX_DISTANCE = [False, False, False, False]
    ANGLE_RANGE = 7  # 角度范围（±degree）


class LidarData:
    """雷达数据管理类"""

    def __init__(self):
        self.data = []
        self.params = {"angle_min": 0, "angle_max": 0, "angle_increment": 0.1}

    def update(self, msg: LaserScan):
        """更新雷达数据"""
        self.params["angle_min"] = msg.angle_min
        self.params["angle_max"] = msg.angle_max
        self.params["angle_increment"] = msg.angle_increment
        self.data = msg.ranges

    def is_valid(self):
        """检查数据是否有效"""
        return len(self.data) > 0


class AngleUtils:
    """角度处理工具类"""

    @staticmethod
    def normalize_angle(angle):
        """将角度归一化到 [-pi, pi]"""
        return math.atan2(math.sin(angle), math.cos(angle))

    @staticmethod
    def degrees_to_radians(degrees):
        return math.radians(degrees)

    @staticmethod
    def radians_to_degrees(radians):
        return math.degrees(radians)


class LidarProcessor:
    """雷达数据处理类"""

    @staticmethod
    def get_angle_index(angle_rad, params):
        """获取角度对应的激光雷达数组索引"""
        index_range = int(
            (params["angle_max"] - params["angle_min"]) / params["angle_increment"]
        )
        if index_range <= 0:
            rospy.logerr("Invalid angle range or increment.")
            return -1

        angle_rad = AngleUtils.normalize_angle(angle_rad)
        index = (
            int((angle_rad - params["angle_min"]) / params["angle_increment"])
            % index_range
        )
        return index

    @staticmethod
    def get_distance_at_angle(angle_deg, lidar_data, params):
        """获取指定角度的距离"""
        angle_rad = math.radians(angle_deg)
        index = LidarProcessor.get_angle_index(angle_rad, params)
        if 0 <= index < len(lidar_data.data):
            return lidar_data.data[index]
        return float("inf")

    @staticmethod
    def get_max_distance_in_range(angle_deg, lidar_data, params, range_deg):
        """获取指定角度范围内的最大距离并乘以余弦值"""
        max_distance = float("-inf")
        best_distance = float("inf")
        angle_increment = math.degrees(params["angle_increment"])

        start_angle = angle_deg - range_deg
        end_angle = angle_deg + range_deg
        num_steps = int(2 * range_deg / angle_increment) + 1

        for i in range(num_steps):
            current_angle = start_angle + i * angle_increment
            distance = LidarProcessor.get_distance_at_angle(
                current_angle, lidar_data, params
            )

            if distance != float("inf") and distance > max_distance:
                max_distance = distance
                offset_angle = current_angle - angle_deg
                projected_distance = distance * math.cos(math.radians(offset_angle))
                best_distance = projected_distance

        return best_distance if best_distance != float("inf") else float("inf")


class RobotStatusDetector:
    """机器人状态检测类"""

    @staticmethod
    def get_robot_status(current_angle):
        """根据当前角度获取机器人状态"""
        alpha = RobotConfig.SIDE_OCCLUSION_ANGLE
        beta = RobotConfig.BOTTOM_OCCLUSION_ANGLE

        if -alpha < current_angle < alpha:
            return 0  # 屁股朝后
        elif alpha < current_angle < beta:
            return 1  # 屁股朝左后
        elif beta < current_angle:
            return 2  # 屁股朝左前
        elif -beta < current_angle < -alpha:
            return 3  # 屁股朝右后
        elif current_angle < -beta:
            return 4  # 屁股朝右前
        return 0


class PositionResult:
    """位置计算结果类"""

    def __init__(self):
        self.absolute_x = 0.0
        self.absolute_y = 0.0
        self.distance_to_basket = 0.0
        self.target_yaw_angle = 0.0
        self.source_lidar = "unknown"  # "left", "right", "mixed"
        self.selection_reason = ""  # 选择原因


class PositionCalculator:
    """位置计算类"""

    def __init__(self):
        self.config = RobotConfig()
        self.lidar_distance = math.sqrt(
            self.config.LIDAR1_TO_BASE["x"] ** 2 + self.config.LIDAR1_TO_BASE["y"] ** 2
        )
        self.lidar_angle = math.degrees(
            math.atan2(
                -self.config.LIDAR1_TO_BASE["x"], -self.config.LIDAR1_TO_BASE["y"]
            )
        )

    def get_adjusted_angles(self, current_angle):
        """获取调整后的角度"""
        # 左雷达角度调整
        origin_angle_left = [
            angle - self.config.LIDAR1_TO_BASE["yaw"]
            for angle in self.config.TARGET_ANGLES
        ]
        adjusted_angle_left = [
            (angle - current_angle) % 360 for angle in origin_angle_left
        ]

        # 右雷达角度调整
        origin_angle_right = [
            angle - self.config.LIDAR2_TO_BASE["yaw"]
            for angle in self.config.TARGET_ANGLES
        ]
        adjusted_angle_right = [
            (angle - current_angle) % 360 for angle in origin_angle_right
        ]

        return adjusted_angle_left, adjusted_angle_right

    def get_lidar_distances(self, lidar_data_left, lidar_data_right, adjusted_angles):
        """获取雷达距离数据"""
        adjusted_angle_left, adjusted_angle_right = adjusted_angles
        lidar1_distances = []
        lidar2_distances = []

        for i, _ in enumerate(self.config.TARGET_ANGLES):
            # 左雷达距离
            if self.config.USE_MAX_DISTANCE[i]:
                dist1 = LidarProcessor.get_max_distance_in_range(
                    adjusted_angle_left[i],
                    lidar_data_left,
                    lidar_data_left.params,
                    self.config.ANGLE_RANGE,
                )
            else:
                dist1 = LidarProcessor.get_distance_at_angle(
                    adjusted_angle_left[i], lidar_data_left, lidar_data_left.params
                )
            lidar1_distances.append(dist1)

            # 右雷达距离
            if self.config.USE_MAX_DISTANCE[i]:
                dist2 = LidarProcessor.get_max_distance_in_range(
                    adjusted_angle_right[i],
                    lidar_data_right,
                    lidar_data_right.params,
                    self.config.ANGLE_RANGE,
                )
            else:
                dist2 = LidarProcessor.get_distance_at_angle(
                    adjusted_angle_right[i], lidar_data_right, lidar_data_right.params
                )
            lidar2_distances.append(dist2)

        return lidar1_distances, lidar2_distances

    def get_target_mapping(self, status):
        """根据状态获取目标映射"""
        target_mappings = {
            0: [1, 3, 0, 0],  # 后
            1: [1, 1, 0, 0],  # 左后
            2: [1, 1, 2, 0],  # 左前
            3: [3, 1, 0, 0],  # 右后
            4: [3, 1, 0, 2],  # 右前
        }
        return target_mappings.get(status, [1, 3, 0, 0])

    def calculate_direct_distances(self, status, lidar1_distances, lidar2_distances):
        """计算直接距离"""
        adjusted_target = self.get_target_mapping(status)

        if status == 0:
            direct_x_lld = lidar1_distances[adjusted_target[0]]
            direct_x_rld = lidar2_distances[adjusted_target[1]]
            direct_y_lld = lidar1_distances[adjusted_target[2]]
            direct_y_rld = lidar2_distances[adjusted_target[3]]
        elif status == 1:
            direct_x_lld = lidar1_distances[adjusted_target[0]]
            direct_x_rld = (
                self.config.FIELD_WIDTH - lidar2_distances[adjusted_target[1]]
            )
            direct_y_lld = lidar1_distances[adjusted_target[2]]
            direct_y_rld = lidar2_distances[adjusted_target[3]]
        elif status == 2:
            direct_x_lld = lidar1_distances[adjusted_target[0]]
            direct_x_rld = (
                self.config.FIELD_WIDTH - lidar2_distances[adjusted_target[1]]
            )
            direct_y_lld = (
                self.config.FIELD_LENGTH - lidar1_distances[adjusted_target[2]]
            )
            direct_y_rld = lidar2_distances[adjusted_target[3]]
        elif status == 3:
            direct_x_lld = (
                self.config.FIELD_WIDTH - lidar1_distances[adjusted_target[0]]
            )
            direct_x_rld = lidar2_distances[adjusted_target[1]]
            direct_y_lld = lidar1_distances[adjusted_target[2]]
            direct_y_rld = lidar2_distances[adjusted_target[3]]
        elif status == 4:
            direct_x_lld = (
                self.config.FIELD_WIDTH - lidar1_distances[adjusted_target[0]]
            )
            direct_x_rld = lidar2_distances[adjusted_target[1]]
            direct_y_lld = lidar1_distances[adjusted_target[2]]
            direct_y_rld = (
                self.config.FIELD_LENGTH - lidar2_distances[adjusted_target[3]]
            )

        return direct_x_lld, direct_x_rld, direct_y_lld, direct_y_rld

    def smart_position_selection_status0(
        self, robot_x_lld, robot_x_rld, robot_y_lld, robot_y_rld, current_angle
    ):
        """
        Status 0 的智能位置选择逻辑
        - Y值选择：取两个雷达得到的Y值中更大的一个
        - X值选择：选择距离两边更远的那个X值
        """
        result = PositionResult()

        # 转换为绝对坐标
        absolute_x_lloc = robot_x_lld
        absolute_x_rloc = self.config.FIELD_WIDTH - robot_x_rld
        absolute_y_lloc = robot_y_lld
        absolute_y_rloc = robot_y_rld

        # Y值选择：取更大的Y值
        if absolute_y_lloc > absolute_y_rloc:
            result.absolute_y = absolute_y_lloc
            y_source = "left"
        else:
            result.absolute_y = absolute_y_rloc
            y_source = "right"

        # X值选择：选择距离两边更远的那个
        # 计算左雷达得到的X到两边的距离
        left_x_to_left_wall = absolute_x_lloc
        left_x_to_right_wall = self.config.FIELD_WIDTH - absolute_x_lloc
        left_x_min_distance = min(left_x_to_left_wall, left_x_to_right_wall)

        # 计算右雷达得到的X到两边的距离
        right_x_to_left_wall = absolute_x_rloc
        right_x_to_right_wall = self.config.FIELD_WIDTH - absolute_x_rloc
        right_x_min_distance = min(right_x_to_left_wall, right_x_to_right_wall)

        # 选择距离两边更远的X值
        if left_x_min_distance > right_x_min_distance:
            result.absolute_x = absolute_x_lloc
            x_source = "left"
        else:
            result.absolute_x = absolute_x_rloc
            x_source = "right"

        # 设置选择原因
        result.selection_reason = (
            f"Y from {y_source} lidar (Y_left={absolute_y_lloc:.3f}, Y_right={absolute_y_rloc:.3f}), "
            f"X from {x_source} lidar (left_min_dist={left_x_min_distance:.3f}, right_min_dist={right_x_min_distance:.3f})"
        )

        if y_source == x_source:
            result.source_lidar = y_source
        else:
            result.source_lidar = "mixed"

        # 计算到篮筐的距离和角度
        result.distance_to_basket = math.sqrt(
            (self.config.BASKET_POS["x"] - result.absolute_x) ** 2
            + (self.config.BASKET_POS["y"] - result.absolute_y) ** 2
        )
        result.target_yaw_angle = math.degrees(
            math.atan2(
                (self.config.BASKET_POS["x"] - result.absolute_x),
                (self.config.BASKET_POS["y"] - result.absolute_y),
            )
        )

        return result

    def smart_position_selection_status1(
        self, robot_x_lld, robot_x_rld, robot_y_lld, robot_y_rld, current_angle
    ):
        """
        Status 1 的智能位置选择逻辑
        您可以在这里实现自定义的选择逻辑
        """
        result = PositionResult()

        # 这里是默认实现，您可以根据需要修改
        absolute_x_lloc = robot_x_lld
        absolute_x_rloc = self.config.FIELD_WIDTH - robot_x_rld
        absolute_y_lloc = robot_y_lld
        absolute_y_rloc = robot_y_rld

        # 默认使用左雷达的结果
        result.absolute_x = absolute_x_lloc
        result.absolute_y = absolute_y_lloc
        result.source_lidar = "left"
        result.selection_reason = "Status 1 - Default left lidar selection (待自定义)"

        # 计算到篮筐的距离和角度
        result.distance_to_basket = math.sqrt(
            (self.config.BASKET_POS["x"] - result.absolute_x) ** 2
            + (self.config.BASKET_POS["y"] - result.absolute_y) ** 2
        )
        result.target_yaw_angle = math.degrees(
            math.atan2(
                (self.config.BASKET_POS["x"] - result.absolute_x),
                (self.config.BASKET_POS["y"] - result.absolute_y),
            )
        )

        return result

    def smart_position_selection_status2(
        self, robot_x_lld, robot_x_rld, robot_y_lld, robot_y_rld, current_angle
    ):
        """Status 2 的智能位置选择逻辑"""
        result = PositionResult()

        # 默认实现，您可以根据需要修改
        absolute_x_lloc = robot_x_lld
        absolute_x_rloc = self.config.FIELD_WIDTH - robot_x_rld
        absolute_y_lloc = self.config.FIELD_LENGTH - robot_y_lld
        absolute_y_rloc = robot_y_rld

        result.absolute_x = absolute_x_lloc
        result.absolute_y = absolute_y_lloc
        result.source_lidar = "left"
        result.selection_reason = "Status 2 - Default left lidar selection (待自定义)"

        result.distance_to_basket = math.sqrt(
            (self.config.BASKET_POS["x"] - result.absolute_x) ** 2
            + (self.config.BASKET_POS["y"] - result.absolute_y) ** 2
        )
        result.target_yaw_angle = math.degrees(
            math.atan2(
                (self.config.BASKET_POS["x"] - result.absolute_x),
                (self.config.BASKET_POS["y"] - result.absolute_y),
            )
        )

        return result

    def smart_position_selection_status3(
        self, robot_x_lld, robot_x_rld, robot_y_lld, robot_y_rld, current_angle
    ):
        """Status 3 的智能位置选择逻辑"""
        result = PositionResult()

        # 默认实现，您可以根据需要修改
        absolute_x_lloc = self.config.FIELD_WIDTH - robot_x_lld
        absolute_x_rloc = robot_x_rld
        absolute_y_lloc = robot_y_lld
        absolute_y_rloc = robot_y_rld

        result.absolute_x = absolute_x_rloc
        result.absolute_y = absolute_y_rloc
        result.source_lidar = "right"
        result.selection_reason = "Status 3 - Default right lidar selection (待自定义)"

        result.distance_to_basket = math.sqrt(
            (self.config.BASKET_POS["x"] - result.absolute_x) ** 2
            + (self.config.BASKET_POS["y"] - result.absolute_y) ** 2
        )
        result.target_yaw_angle = math.degrees(
            math.atan2(
                (self.config.BASKET_POS["x"] - result.absolute_x),
                (self.config.BASKET_POS["y"] - result.absolute_y),
            )
        )

        return result

    def smart_position_selection_status4(
        self, robot_x_lld, robot_x_rld, robot_y_lld, robot_y_rld, current_angle
    ):
        """Status 4 的智能位置选择逻辑"""
        result = PositionResult()

        # 默认实现，您可以根据需要修改
        absolute_x_lloc = self.config.FIELD_WIDTH - robot_x_lld
        absolute_x_rloc = robot_x_rld
        absolute_y_lloc = robot_y_lld
        absolute_y_rloc = self.config.FIELD_LENGTH - robot_y_rld

        result.absolute_x = absolute_x_rloc
        result.absolute_y = absolute_y_rloc
        result.source_lidar = "right"
        result.selection_reason = "Status 4 - Default right lidar selection (待自定义)"

        result.distance_to_basket = math.sqrt(
            (self.config.BASKET_POS["x"] - result.absolute_x) ** 2
            + (self.config.BASKET_POS["y"] - result.absolute_y) ** 2
        )
        result.target_yaw_angle = math.degrees(
            math.atan2(
                (self.config.BASKET_POS["x"] - result.absolute_x),
                (self.config.BASKET_POS["y"] - result.absolute_y),
            )
        )

        return result

    def smart_position_selection(
        self, status, robot_x_lld, robot_x_rld, robot_y_lld, robot_y_rld, current_angle
    ):
        """智能位置选择主函数"""
        selection_functions = {
            0: self.smart_position_selection_status0,
            1: self.smart_position_selection_status1,
            2: self.smart_position_selection_status2,
            3: self.smart_position_selection_status3,
            4: self.smart_position_selection_status4,
        }

        selection_func = selection_functions.get(
            status, self.smart_position_selection_status0
        )
        return selection_func(
            robot_x_lld, robot_x_rld, robot_y_lld, robot_y_rld, current_angle
        )


class DualLidarLocalization:
    """双雷达定位主类"""

    def __init__(self):
        self.current_angle = 0
        self.lidar1_data = LidarData()
        self.lidar2_data = LidarData()
        self.position_calculator = PositionCalculator()
        self.robot_position = {"x": 0.0, "y": 0.0, "yaw": 0.0}

        # 初始化ROS节点和订阅者
        rospy.init_node("dual_lidar_localization", anonymous=True)
        rospy.Subscriber("/imu", Imu, self.read_imu)
        rospy.Subscriber("/LeftLidar/scan", LaserScan, self.lidar1_callback)
        rospy.Subscriber("/RightLidar/scan", LaserScan, self.lidar2_callback)

    def read_imu(self, msg: Imu):
        """读取IMU数据"""
        orientation = msg.orientation
        _, _, yaw = euler_from_quaternion(
            [orientation.x, orientation.y, orientation.z, orientation.w]
        )
        self.current_angle = -math.degrees(yaw)

    def lidar1_callback(self, msg: LaserScan):
        """左雷达数据回调"""
        self.lidar1_data.update(msg)

    def lidar2_callback(self, msg: LaserScan):
        """右雷达数据回调"""
        self.lidar2_data.update(msg)

    def calculate_robot_position(self, port: SerialPorter):
        """计算机器人位置"""
        if not (self.lidar1_data.is_valid() and self.lidar2_data.is_valid()):
            return

        # 获取机器人状态
        status = RobotStatusDetector.get_robot_status(self.current_angle)
        rospy.loginfo(f"当前状态: {status}")

        # 获取调整后的角度
        adjusted_angles = self.position_calculator.get_adjusted_angles(
            self.current_angle
        )

        # 获取距离数据
        lidar1_distances, lidar2_distances = (
            self.position_calculator.get_lidar_distances(
                self.lidar1_data, self.lidar2_data, adjusted_angles
            )
        )

        # 计算直接距离
        direct_x_lld, direct_x_rld, direct_y_lld, direct_y_rld = (
            self.position_calculator.calculate_direct_distances(
                status, lidar1_distances, lidar2_distances
            )
        )

        # 计算位置偏移
        dis = self.position_calculator.lidar_distance
        angle = self.position_calculator.lidar_angle

        delta_x_lld = dis * math.sin(math.radians(angle + self.current_angle))
        delta_x_rld = dis * math.sin(math.radians(angle - self.current_angle))
        delta_y_lld = dis * math.cos(math.radians(angle + self.current_angle))
        delta_y_rld = dis * math.cos(math.radians(angle - self.current_angle))

        # 计算机器人位置
        robot_x_lld = direct_x_lld + delta_x_lld
        robot_x_rld = direct_x_rld + delta_x_rld
        robot_y_lld = direct_y_lld + delta_y_lld
        robot_y_rld = direct_y_rld + delta_y_rld

        # 使用智能选择逻辑
        position_result = self.position_calculator.smart_position_selection(
            status,
            robot_x_lld,
            robot_x_rld,
            robot_y_lld,
            robot_y_rld,
            self.current_angle,
        )

        # 打印调试信息
        self._print_debug_info(
            status,
            direct_x_lld,
            direct_x_rld,
            direct_y_lld,
            direct_y_rld,
            delta_x_lld,
            delta_x_rld,
            delta_y_lld,
            delta_y_rld,
            robot_x_lld,
            robot_x_rld,
            robot_y_lld,
            robot_y_rld,
            position_result,
            angle,
        )

        # 发送数据
        current_angle_radian = math.radians(self.current_angle)
        target_angles_radian = math.radians(position_result.target_yaw_angle)
        data_to_send = [target_angles_radian, position_result.distance_to_basket]
        port.send_data(data_to_send)
        print(f"发送数据: {data_to_send}")

    def _print_debug_info(
        self,
        status,
        direct_x_lld,
        direct_x_rld,
        direct_y_lld,
        direct_y_rld,
        delta_x_lld,
        delta_x_rld,
        delta_y_lld,
        delta_y_rld,
        robot_x_lld,
        robot_x_rld,
        robot_y_lld,
        robot_y_rld,
        position_result,
        angle,
    ):
        """打印调试信息"""
        print(f"[状态] Status: {status}")
        print(f"[角度] current_angle: {self.current_angle:.2f}°， angle: {angle:.2f}°")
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

        print(f"[智能选择] 选择原因: {position_result.selection_reason}")
        print(
            f"[最终结果] 绝对坐标: x={position_result.absolute_x:.5f}, y={position_result.absolute_y:.5f}"
        )
        print(
            f"[最终结果] 离篮筐距离: {position_result.distance_to_basket:.5f}, 目标角度: {position_result.target_yaw_angle:.2f}°"
        )
        print(f"[最终结果] 数据源: {position_result.source_lidar}")

        roll_yaw_angle = position_result.target_yaw_angle - self.current_angle
        print(f"[最终结果] 还需要旋转的角度: {roll_yaw_angle:.2f}°")
        print("-" * 80)

    def run(self):
        """运行主循环"""
        rate = rospy.Rate(5)

        rospy.loginfo("等待接收激光雷达数据...")
        while (
            not (self.lidar1_data.is_valid() and self.lidar2_data.is_valid())
            and not rospy.is_shutdown()
        ):
            rospy.sleep(0.1)

        rospy.loginfo("已接收到雷达数据...")
        rospy.loginfo("等IMU数据稳定...")
        rospy.sleep(2)

        rospy.loginfo("开始定位循环...")
        port = SerialPorter("/dev/ttyUSB0")
        port.open_port()

        try:
            while not rospy.is_shutdown():
                self.calculate_robot_position(port=port)
                rate.sleep()
        except KeyboardInterrupt:
            rospy.loginfo("接受到中断信号，正在关闭....")
        finally:
            port.close_port()
            rospy.loginfo("关闭串口，结束程序")


def main():
    """主函数"""
    try:
        localization = DualLidarLocalization()
        localization.run()
    except rospy.ROSInterruptException:
        pass


if __name__ == "__main__":
    main()
