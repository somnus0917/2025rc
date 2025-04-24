#!/usr/bin/env python3

import rospy
import tf2_ros
import geometry_msgs.msg
import math
from tf.transformations import quaternion_from_euler
from tf_conversions import transformations
from geometry_msgs.msg import PoseStamped, Pose ,Twist, Point, Quaternion, Vector3
from std_msgs.msg import Header
from nav_msgs.msg import Odometry
import tf

# 全局变量，用于存储机器人位置
current_x = 0.0
current_y = 0.0
current_theta = 0.0

def get_robot_pose(req):
    """创建并返回包含当前机器人位姿的 PoseStamped 消息"""
    pose = PoseStamped()
    pose.header.stamp = rospy.Time.now()
    pose.header.frame_id = 'world'
    
    # 填充位置信息（从全局变量获取）
    pose.pose.position.x = current_x
    pose.pose.position.y = current_y
    pose.pose.position.z = 0.0
    
    # 填充方向信息（从全局变量获取）
    q = transformations.quaternion_from_euler(0, 0, current_theta)
    pose.pose.orientation.x = q[0]
    pose.pose.orientation.y = q[1]
    pose.pose.orientation.z = q[2]
    pose.pose.orientation.w = q[3]
    
    return pose

class OdometryPublisher:
    """机器人里程计发布器类，负责将机器人位置信息发布为nav_msgs/Odometry格式"""
    
    def __init__(self, publish_rate=50.0, linear_velocity=0.1, angular_velocity=0.2, frame_id='odom', child_frame_id='base_link'):
        """初始化里程计发布器"""
        # 声明全局变量
        global current_x, current_y, current_theta
        
        # 运动参数
        self.publish_rate = publish_rate
        self.linear_velocity = linear_velocity
        self.angular_velocity = angular_velocity
        
        # 坐标系设置
        self.frame_id = frame_id
        self.child_frame_id = child_frame_id
        
        # 初始化机器人位置
        current_x = 0.0
        current_y = 0.0
        current_theta = 0.0  # 偏航角（弧度）
        self.last_time = rospy.Time.now()
        
        # 创建发布器
        self.odom_pub = rospy.Publisher('odom', Odometry, queue_size=50)
        
        # 创建定时器
        self.timer = rospy.Timer(rospy.Duration(1.0 / self.publish_rate), self.publish_odometry)
        
        rospy.loginfo("Odometry Publisher Parameters:")
        rospy.loginfo("  publish_rate: %.2f Hz", self.publish_rate)
        rospy.loginfo("  sim_linear_velocity: %.2f m/s", self.linear_velocity)
        rospy.loginfo("  sim_angular_velocity: %.2f rad/s", self.angular_velocity)
        rospy.loginfo("  frame_id: %s", self.frame_id)
        rospy.loginfo("  child_frame_id: %s", self.child_frame_id)
    
    def update_position(self, dt):
        """更新机器人位置"""
        global current_x, current_y, current_theta
        
        # 简单的里程计模拟
        delta_x = self.linear_velocity * math.cos(current_theta) * dt
        delta_y = self.linear_velocity * math.sin(current_theta) * dt
        delta_theta = self.angular_velocity * dt
        
        current_x += delta_x
        current_y += delta_y
        current_theta += delta_theta
    
    def publish_odometry(self, event):
        """发布里程计数据"""
        global current_x, current_y, current_theta
        
        current_time = rospy.Time.now()
        dt = (current_time - self.last_time).to_sec()
        self.last_time = current_time
        
        # 更新位置
        self.update_position(dt)
        
        # 创建四元数
        odom_quat = tf.transformations.quaternion_from_euler(0, 0, current_theta)
        
        # 发布里程计消息
        odom = Odometry()
        odom.header.stamp = current_time
        odom.header.frame_id = self.frame_id
        
        # 设置位置
        odom.pose.pose = Pose(Point(current_x, current_y, 0.0), Quaternion(*odom_quat))
        
        # 设置速度
        odom.child_frame_id = self.child_frame_id
        odom.twist.twist = Twist(Vector3(self.linear_velocity, 0, 0), Vector3(0, 0, self.angular_velocity))
        
        # 添加协方差
        # 这里使用简单的协方差矩阵，实际应用中应该根据传感器特性调整
        odom.pose.covariance = [0.001, 0, 0, 0, 0, 0,
                                0, 0.001, 0, 0, 0, 0,
                                0, 0, 0.001, 0, 0, 0,
                                0, 0, 0, 0.001, 0, 0,
                                0, 0, 0, 0, 0.001, 0,
                                0, 0, 0, 0, 0, 0.001]
        odom.twist.covariance = [0.001, 0, 0, 0, 0, 0,
                                0, 0.001, 0, 0, 0, 0,
                                0, 0, 0.001, 0, 0, 0,
                                0, 0, 0, 0.001, 0, 0,
                                0, 0, 0, 0, 0.001, 0,
                                0, 0, 0, 0, 0, 0.001]
        
        # 发布里程计消息
        self.odom_pub.publish(odom)
        
        # 可选：发布tf变换
        # odom_broadcaster = tf.TransformBroadcaster()
        # odom_broadcaster.sendTransform(
        #     (current_x, current_y, 0.),
        #     odom_quat,
        #     current_time,
        #     self.child_frame_id,
        #     self.frame_id
        # )
class RobotMotionSimulator:
    """机器人运动模拟器类，负责模拟机器人的运动"""
    
    def __init__(self, publish_rate=50.0, linear_velocity=0.1, angular_velocity=0.2):
        """初始化机器人运动模拟器"""
        # 声明全局变量
        global current_x, current_y, current_theta
        
        # 运动参数
        self.publish_rate = publish_rate
        self.linear_velocity = linear_velocity
        self.angular_velocity = angular_velocity
        
        # 初始化机器人位置
        current_x = 0.0
        current_y = 0.0
        current_theta = 0.0  # 偏航角（弧度）
        self.last_time = rospy.Time.now()
        
        rospy.loginfo("Robot Motion Simulator Parameters:")
        rospy.loginfo("  publish_rate: %.2f Hz", self.publish_rate)
        rospy.loginfo("  sim_linear_velocity: %.2f m/s", self.linear_velocity)
        rospy.loginfo("  sim_angular_velocity: %.2f rad/s", self.angular_velocity)
    
    def update_position(self, dt):
        """更新机器人位置"""
        global current_x, current_y, current_theta
        
        # 简单的里程计模拟
        delta_x = self.linear_velocity * math.cos(current_theta) * dt
        delta_y = self.linear_velocity * math.sin(current_theta) * dt
        delta_theta = self.angular_velocity * dt
        
        current_x += delta_x
        current_y += delta_y
        current_theta += delta_theta

class TfBroadcasterNode:
    """TF广播节点类，负责处理静态和动态坐标变换"""
    
    def __init__(self, use_simulation):
        """初始化TF广播节点
        
        Args:
            use_simulation (bool): 是否使用模拟运动，默认为True。如果为False，则需要订阅外部的IMU数据。
        """
        # 初始化 ROS 节点
        rospy.init_node('tf_broadcaster_node')
        
        # 声明全局变量
        global current_x, current_y, current_theta
        
        rospy.loginfo("Starting TF Broadcaster Node")
        
        # 记录是否使用模拟
        self.use_simulation = use_simulation
        
        # 初始化传感器偏移参数
        self._init_sensor_params()
        
        # 设置静态变换广播器
        self._setup_static_transforms()
        
        # 设置动态变换广播器
        self._setup_dynamic_transforms()
        
        # 设置位姿发布器和服务
        self._setup_pose_publishers()
        
        # 如果使用模拟，创建模拟器
        if self.use_simulation:
            self.motion_simulator = RobotMotionSimulator(
                publish_rate=self.publish_rate,
                linear_velocity=self.linear_velocity,
                angular_velocity=self.angular_velocity
            )
            # self.motion_simulator = OdometryPublisher(
            #     publish_rate=self.publish_rate,
            #     linear_velocity=self.linear_velocity,
            #     angular_velocity=self.angular_velocity
            # )
        else:
            # 如果不使用模拟，订阅外部IMU数据
            self._setup_imu_subscriber()
            
        # 记录时间
        self.last_time = rospy.Time.now()
    
    def _init_sensor_params(self):
        """初始化传感器偏移参数"""
        # LiDAR 偏移量
        self.lidar_offset_x = rospy.get_param('~lidar_offset/x', 0.1)  # 示例：LiDAR 前移 10cm
        self.lidar_offset_y = rospy.get_param('~lidar_offset/y', 0.0)
        self.lidar_offset_z = rospy.get_param('~lidar_offset/z', 0.2)  # 示例：LiDAR 上移 20cm
        self.lidar_offset_roll = rospy.get_param('~lidar_offset/roll', 0.0)  # 单位：弧度
        self.lidar_offset_pitch = rospy.get_param('~lidar_offset/pitch', 0.0)
        self.lidar_offset_yaw = rospy.get_param('~lidar_offset/yaw', 0.0)
        
        # IMU 偏移量
        self.imu_offset_x = rospy.get_param('~imu_offset/x', 0.0)
        self.imu_offset_y = rospy.get_param('~imu_offset/y', 0.05)  # 示例：IMU 左移 5cm
        self.imu_offset_z = rospy.get_param('~imu_offset/z', 0.1)   # 示例：IMU 上移 10cm
        self.imu_offset_roll = rospy.get_param('~imu_offset/roll', 0.0)
        self.imu_offset_pitch = rospy.get_param('~imu_offset/pitch', 0.0)
        self.imu_offset_yaw = rospy.get_param('~imu_offset/yaw', 0.0)
        
        # 动态TF参数
        self.publish_rate = rospy.get_param('~dynamic_tf_publish_rate', 50.0)
        self.linear_velocity = rospy.get_param('~sim_linear_velocity', 0.1)
        self.angular_velocity = rospy.get_param('~sim_angular_velocity', 0.2)
        
        # IMU订阅相关参数
        self.imu_topic = rospy.get_param('~imu_topic', '/Odometry')
        self.use_simulation = rospy.get_param('~use_simulation')         #关键在于这里
        
        # 记录参数到日志
        rospy.loginfo("LiDAR Offset (base_link -> lidar_link): x=%.2f, y=%.2f, z=%.2f, R=%.2f, P=%.2f, Y=%.2f",
                     self.lidar_offset_x, self.lidar_offset_y, self.lidar_offset_z, 
                     self.lidar_offset_roll, self.lidar_offset_pitch, self.lidar_offset_yaw)
        rospy.loginfo("IMU Offset (base_link -> imu_link): x=%.2f, y=%.2f, z=%.2f, R=%.2f, P=%.2f, Y=%.2f",
                     self.imu_offset_x, self.imu_offset_y, self.imu_offset_z, 
                     self.imu_offset_roll, self.imu_offset_pitch, self.imu_offset_yaw)
        
        if self.use_simulation:
            rospy.loginfo("Using SIMULATION mode")
            rospy.loginfo("Dynamic TF (world -> base_link) Parameters:")
            rospy.loginfo("  publish_rate: %.2f Hz", self.publish_rate)
            rospy.loginfo("  sim_linear_velocity: %.2f m/s", self.linear_velocity)
            rospy.loginfo("  sim_angular_velocity: %.2f rad/s", self.angular_velocity)
        else:
            rospy.loginfo("Using REAL IMU data mode")
            rospy.loginfo("  IMU topic: %s", self.imu_topic)
    
    def _setup_static_transforms(self):
        """设置并发布静态坐标变换"""
        self.static_broadcaster = tf2_ros.StaticTransformBroadcaster()
        static_transforms = []
        
        # 变换：base_link -> lidar_link
        static_transform_lidar = geometry_msgs.msg.TransformStamped()
        static_transform_lidar.header.stamp = rospy.Time.now()
        static_transform_lidar.header.frame_id = "base_link"
        static_transform_lidar.child_frame_id = "lidar_link"
        static_transform_lidar.transform.translation.x = self.lidar_offset_x
        static_transform_lidar.transform.translation.y = self.lidar_offset_y
        static_transform_lidar.transform.translation.z = self.lidar_offset_z
        
        # 使用 tf_conversions 库将 RPY 转换为四元数
        q_lidar = transformations.quaternion_from_euler(
            self.lidar_offset_roll, self.lidar_offset_pitch, self.lidar_offset_yaw)
        static_transform_lidar.transform.rotation.x = q_lidar[0]
        static_transform_lidar.transform.rotation.y = q_lidar[1]
        static_transform_lidar.transform.rotation.z = q_lidar[2]
        static_transform_lidar.transform.rotation.w = q_lidar[3]
        static_transforms.append(static_transform_lidar)
        
        # 变换：base_link -> imu_link
        static_transform_imu = geometry_msgs.msg.TransformStamped()
        static_transform_imu.header.stamp = rospy.Time.now()
        static_transform_imu.header.frame_id = "base_link"
        static_transform_imu.child_frame_id = "imu_link"
        static_transform_imu.transform.translation.x = self.imu_offset_x
        static_transform_imu.transform.translation.y = self.imu_offset_y
        static_transform_imu.transform.translation.z = self.imu_offset_z
        
        # 使用 tf_conversions 库将 RPY 转换为四元数
        q_imu = transformations.quaternion_from_euler(
            self.imu_offset_roll, self.imu_offset_pitch, self.imu_offset_yaw)
        static_transform_imu.transform.rotation.x = q_imu[0]
        static_transform_imu.transform.rotation.y = q_imu[1]
        static_transform_imu.transform.rotation.z = q_imu[2]
        static_transform_imu.transform.rotation.w = q_imu[3]
        static_transforms.append(static_transform_imu)
        
        # 发布静态变换
        self.static_broadcaster.sendTransform(static_transforms)
        rospy.loginfo("Published static transforms (base_link -> lidar_link, base_link -> imu_link)")
    
    def _setup_dynamic_transforms(self):
        """设置动态坐标变换广播器"""
        self.dynamic_broadcaster = tf2_ros.TransformBroadcaster()
        self.rate = rospy.Rate(self.publish_rate)
    
    def _setup_imu_subscriber(self):
        """设置 IMU 数据订阅器。当使用真实 IMU 数据时调用此方法"""
        # 订阅 IMU 数据话题
        rospy.Subscriber(self.imu_topic, Odometry, self._imu_callback)
        rospy.loginfo("Subscribed to IMU topic: %s", self.imu_topic)
    
    def _imu_callback(self, msg):
        """IMU 数据回调函数，处理接收到的 IMU 数据"""
        global current_x, current_y, current_theta
        
        # 从 IMU 消息中提取位置信息
        current_x = msg.pose.position.x
        current_y = msg.pose.position.y
        
        # 从四元数中提取偏航角
        qx = msg.pose.orientation.x
        qy = msg.pose.orientation.y
        qz = msg.pose.orientation.z
        qw = msg.pose.orientation.w
        
        # 将四元数转换为欧拉角
        euler = transformations.euler_from_quaternion([qx, qy, qz, qw])
        current_theta = euler[2]  # 偏航角是 z 轴旋转角度
        
        rospy.logdebug("Received IMU data: x=%.2f, y=%.2f, theta=%.2f", current_x, current_y, current_theta)
    
    def _setup_pose_publishers(self):
        """设置位姿发布器和服务"""
        # 创建话题发布器，定期发布机器人、IMU和雷达的位置
        self.robot_pose_pub = rospy.Publisher('robot_pose', PoseStamped, queue_size=10)
        self.lidar_pose_pub = rospy.Publisher('lidar_pose', PoseStamped, queue_size=10)
        self.imu_pose_pub = rospy.Publisher('imu_pose', PoseStamped, queue_size=10)
        rospy.loginfo("创建话题: /robot_pose, /lidar_pose, /imu_pose")
        
        # 添加一个话题回调函数，当有请求时返回当前位置
        rospy.Subscriber('request_robot_pose', PoseStamped, self._get_pose_callback)
    
    def _get_pose_callback(self, msg):
        """位姿请求回调函数"""
        response = get_robot_pose(None)
        self.robot_pose_pub.publish(response)  # 将响应发布到话题上
    
    def _publish_dynamic_transform(self, current_time):
        """发布动态变换（world -> base_link）"""
        global current_x, current_y, current_theta
        
        # 创建动态变换消息：world -> base_link
        dynamic_transform = geometry_msgs.msg.TransformStamped()
        dynamic_transform.header.stamp = current_time
        dynamic_transform.header.frame_id = "world"     # 父坐标系
        dynamic_transform.child_frame_id = "base_link"  # 子坐标系
        dynamic_transform.transform.translation.x = current_x
        dynamic_transform.transform.translation.y = current_y
        dynamic_transform.transform.translation.z = 0.0  # 假设机器人在平面上移动
        
        q_dynamic = transformations.quaternion_from_euler(0, 0, current_theta)  # Roll, Pitch, Yaw
        dynamic_transform.transform.rotation.x = q_dynamic[0]
        dynamic_transform.transform.rotation.y = q_dynamic[1]
        dynamic_transform.transform.rotation.z = q_dynamic[2]
        dynamic_transform.transform.rotation.w = q_dynamic[3]
        
        # 发布动态变换
        self.dynamic_broadcaster.sendTransform(dynamic_transform)
    
    def _publish_robot_pose(self, current_time):
        """发布机器人位姿"""
        global current_x, current_y, current_theta
        
        # 创建并发布机器人位姿消息
        robot_pose = PoseStamped()
        robot_pose.header.stamp = current_time
        robot_pose.header.frame_id = 'world'
        robot_pose.pose.position.x = current_x
        robot_pose.pose.position.y = current_y
        robot_pose.pose.position.z = 0.0
        
        q_pose = transformations.quaternion_from_euler(0, 0, current_theta)
        robot_pose.pose.orientation.x = q_pose[0]
        robot_pose.pose.orientation.y = q_pose[1]
        robot_pose.pose.orientation.z = q_pose[2]
        robot_pose.pose.orientation.w = q_pose[3]
        
        # 发布机器人位姿消息
        self.robot_pose_pub.publish(robot_pose)
    
    def _publish_lidar_pose(self, current_time):
        """发布雷达位姿"""
        global current_x, current_y, current_theta
        
        # 计算并发布雷达的位姿消息
        lidar_pose = PoseStamped()
        lidar_pose.header.stamp = current_time
        lidar_pose.header.frame_id = 'world'
        
        # 计算雷达在世界坐标系中的位置
        # 首先计算旋转矩阵，将当前机器人方向考虑进去
        cos_theta = math.cos(current_theta)
        sin_theta = math.sin(current_theta)
        
        # 将雷达相对于 base_link 的偏移量转换到世界坐标系
        lidar_x_world = current_x + (self.lidar_offset_x * cos_theta - self.lidar_offset_y * sin_theta)
        lidar_y_world = current_y + (self.lidar_offset_x * sin_theta + self.lidar_offset_y * cos_theta)
        lidar_z_world = 0.0 + self.lidar_offset_z  # 假设机器人在平面上
        
        lidar_pose.pose.position.x = lidar_x_world
        lidar_pose.pose.position.y = lidar_y_world
        lidar_pose.pose.position.z = lidar_z_world
        
        # 计算雷达的方向（考虑机器人方向和雷达相对偏移）
        lidar_yaw = current_theta + self.lidar_offset_yaw
        lidar_pitch = self.lidar_offset_pitch
        lidar_roll = self.lidar_offset_roll
        
        q_lidar = transformations.quaternion_from_euler(lidar_roll, lidar_pitch, lidar_yaw)
        lidar_pose.pose.orientation.x = q_lidar[0]
        lidar_pose.pose.orientation.y = q_lidar[1]
        lidar_pose.pose.orientation.z = q_lidar[2]
        lidar_pose.pose.orientation.w = q_lidar[3]
        
        # 发布雷达位姿消息
        self.lidar_pose_pub.publish(lidar_pose)
    
    def _publish_imu_pose(self, current_time):
        """发布IMU位姿"""
        global current_x, current_y, current_theta
        
        # 计算并发布 IMU 的位姿消息
        imu_pose = PoseStamped()
        imu_pose.header.stamp = current_time
        imu_pose.header.frame_id = 'world'
        
        # 计算 IMU 在世界坐标系中的位置
        cos_theta = math.cos(current_theta)
        sin_theta = math.sin(current_theta)
        imu_x_world = current_x + (self.imu_offset_x * cos_theta - self.imu_offset_y * sin_theta)
        imu_y_world = current_y + (self.imu_offset_x * sin_theta + self.imu_offset_y * cos_theta)
        imu_z_world = 0.0 + self.imu_offset_z  # 假设机器人在平面上
        
        imu_pose.pose.position.x = imu_x_world
        imu_pose.pose.position.y = imu_y_world
        imu_pose.pose.position.z = imu_z_world
        
        # 计算 IMU 的方向（考虑机器人方向和 IMU 相对偏移）
        imu_yaw = current_theta + self.imu_offset_yaw
        imu_pitch = self.imu_offset_pitch
        imu_roll = self.imu_offset_roll
        
        q_imu = transformations.quaternion_from_euler(imu_roll, imu_pitch, imu_yaw)
        imu_pose.pose.orientation.x = q_imu[0]
        imu_pose.pose.orientation.y = q_imu[1]
        imu_pose.pose.orientation.z = q_imu[2]
        imu_pose.pose.orientation.w = q_imu[3]
        
        # 发布 IMU 位姿消息
        self.imu_pose_pub.publish(imu_pose)
    
    def run(self):
        """运行节点的主循环"""
        global current_x, current_y, current_theta
        last_time = self.last_time
        
        while not rospy.is_shutdown():
            current_time = rospy.Time.now()
            dt = (current_time - last_time).to_sec()
            
            # 如果使用模拟模式，更新机器人位置
            if self.use_simulation:
                self.motion_simulator.update_position(dt)
            # 如果使用真实 IMU 数据，位置已经在 IMU 回调函数中更新
            
            # 发布动态变换
            self._publish_dynamic_transform(current_time)
            
            # 发布各传感器位姿
            self._publish_robot_pose(current_time)
            self._publish_lidar_pose(current_time)
            self._publish_imu_pose(current_time)
            
            last_time = current_time
            self.rate.sleep()

def main():
    """主函数，初始化并运行 TF 广播节点"""
    try:
        # 从参数服务器获取是否使用模拟模式
        use_simulation = rospy.get_param('~use_simulation', True)
        
        # 创建并运行 TF 广播节点
        node = TfBroadcasterNode(use_simulation=use_simulation)
        node.run()
    except Exception as e:
        rospy.logerr("TF Broadcaster Node error: %s", str(e))

if __name__ == '__main__':
    try:
        main()
    except rospy.ROSInterruptException:
        pass
