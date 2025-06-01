#!/usr/bin/env python3

import rospy
import tf
import math
import random
from nav_msgs.msg import Odometry
from geometry_msgs.msg import Point, Quaternion
from tf.transformations import quaternion_from_euler


class RandomRobotSimulator:
    def __init__(
        self,
        publish_rate=10,
        motion_type="circle",
        radius=1.0,
        base_velocity=0.5,
        noise_level=0.01,
        enable_noise=False,
    ):
        """
        初始化随机机器人模拟器
        :param publish_rate: 数据发布频率 (Hz)
        :param motion_type: 运动模式 ("circle", "random_walk", "sinusoidal")
        :param radius: 圆周运动半径（仅对 circle 模式有效）
        :param base_velocity: 基础速度（m/s 或 rad/s，视模式而定）
        :param noise_level: 位置噪声标准差（m）
        :param enable_noise: 是否添加位置噪声（默认 False）
        """
        rospy.init_node("random_robot_simulator")
        self.publish_rate = publish_rate
        self.motion_type = motion_type.lower()
        self.radius = radius
        self.base_velocity = base_velocity
        self.noise_level = noise_level
        self.enable_noise = enable_noise

        # 初始化状态
        self.current_x = 0.0
        self.current_y = 0.0
        self.yaw = 0.0
        self.current_theta = 0.0  # 用于圆周运动
        self.current_time = 0.0  # 用于正弦轨迹
        self.linear_velocity = 0.0
        self.angular_velocity = 0.0
        self.last_time = rospy.Time.now()

        # TF 广播器
        self.tf_broadcaster = tf.TransformBroadcaster()
        rospy.loginfo(
            f"Random robot simulator started with motion_type: {self.motion_type}, enable_noise: {self.enable_noise}"
        )

        # 随机游走参数
        self.random_direction_change_interval = 1.0  # 每秒更新一次方向
        self.last_direction_change = rospy.Time.now()

    def add_noise(self, value):
        """为数值添加高斯噪声（如果启用）"""
        if self.enable_noise:
            return value + random.gauss(0, self.noise_level)
        return value

    def update_circle(self, dt):
        """更新圆周运动"""
        self.angular_velocity = self.base_velocity  # 角速度
        self.linear_velocity = self.angular_velocity * self.radius  # 线速度 v = ω * r
        self.current_theta += self.angular_velocity * dt
        if self.current_theta > 2 * math.pi:
            self.current_theta -= 2 * math.pi

        self.current_x = self.add_noise(self.radius * math.cos(self.current_theta))
        self.current_y = self.add_noise(self.radius * math.sin(self.current_theta))
        self.yaw = self.current_theta + math.pi / 2  # 朝向为切线方向

    def update_random_walk(self, dt):
        """更新随机游走"""
        # 定期更新随机方向和速度
        current_time = rospy.Time.now()
        if (
            current_time - self.last_direction_change
        ).to_sec() >= self.random_direction_change_interval:
            self.linear_velocity = random.uniform(0.2, self.base_velocity)  # 随机速度
            self.angular_velocity = random.uniform(-1.0, 1.0)  # 随机角速度
            self.last_direction_change = current_time

        # 更新朝向
        self.yaw += self.angular_velocity * dt
        if self.yaw > 2 * math.pi:
            self.yaw -= 2 * math.pi
        elif self.yaw < -2 * math.pi:
            self.yaw += 2 * math.pi

        # 更新位置
        self.current_x += self.add_noise(self.linear_velocity * math.cos(self.yaw) * dt)
        self.current_y += self.add_noise(self.linear_velocity * math.sin(self.yaw) * dt)

    def update_sinusoidal(self, dt):
        """更新正弦轨迹"""
        self.linear_velocity = self.base_velocity  # 沿 x 轴的速度
        self.current_time += dt
        # x 轴匀速移动，y 轴正弦波动
        self.current_x += self.add_noise(self.linear_velocity * dt)
        self.current_y = self.add_noise(self.radius * math.sin(self.current_time))
        # 朝向沿 x 轴正方向（可根据需要调整）
        self.yaw = 0.0
        self.angular_velocity = 0.0

    def update(self, dt):
        """根据运动模式更新状态"""
        if self.motion_type == "circle":
            self.update_circle(dt)
        elif self.motion_type == "random_walk":
            self.update_random_walk(dt)
        elif self.motion_type == "sinusoidal":
            self.update_sinusoidal(dt)
        else:
            rospy.logwarn(
                f"Unknown motion_type: {self.motion_type}, defaulting to circle"
            )
            self.update_circle(dt)

    def publish2topic(self):
        """发布 Odometry 和 TF 数据"""
        odom_pub = rospy.Publisher("/simulator/odom", Odometry, queue_size=10)
        rate = rospy.Rate(self.publish_rate)
        while not rospy.is_shutdown():
            current_time = rospy.Time.now()
            dt = (current_time - self.last_time).to_sec()
            self.last_time = current_time

            self.update(dt)

            # 发布 Odometry
            odom_msg = Odometry()
            odom_msg.header.stamp = current_time
            odom_msg.header.frame_id = "odom"
            odom_msg.child_frame_id = "base_link"

            odom_msg.pose.pose.position = Point(self.current_x, self.current_y, 0.0)
            odom_msg.pose.pose.orientation = Quaternion(
                *quaternion_from_euler(0, 0, self.yaw)
            )
            odom_msg.twist.twist.linear.x = self.linear_velocity
            odom_msg.twist.twist.angular.z = self.angular_velocity

            odom_pub.publish(odom_msg)

            # 广播 TF: odom → base_link
            self.tf_broadcaster.sendTransform(
                (self.current_x, self.current_y, 0),
                quaternion_from_euler(0, 0, self.yaw),
                current_time,
                "base_link",
                "odom",
            )
            rate.sleep()


if __name__ == "__main__":
    try:
        # 可通过参数调整运动模式和噪声
        motion_type = rospy.get_param("~motion_type", "circle")  # 默认圆周运动
        enable_noise = rospy.get_param("~enable_noise", False)  # 默认不添加噪声
        sim = RandomRobotSimulator(
            publish_rate=10,
            motion_type=motion_type,
            radius=1.0,
            base_velocity=0.5,
            noise_level=0.01,
            enable_noise=enable_noise,
        )
        sim.publish2topic()
    except rospy.ROSInterruptException:
        pass
