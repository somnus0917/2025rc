#!/usr/bin/env python3

import rospy
from nav_msgs.msg import Odometry
from tf2_msgs.msg import TFMessage
from tf.transformations import euler_from_quaternion, quaternion_from_euler
import math
from geometry_msgs.msg import PoseStamped
from UART1 import SerialPortHandler

# serial_handler = SerialPortHandler(
#     port="/dev/ttyUSB0", baudrate=115200, timeout=2
# )  # 修改为端口号
# serial_handler.open_port()


dx = 0.1  # 偏移量
dy = 0.0
dz = 0.0
dyaw = 0.0

pose_pub = None  # 发布器


def publish_pose(
    robot_x, robot_y, robot_z, robot_quat, robot_yaw, stamp, frame_id="robot"
):
    global pose_pub

    pose_msg = Odometry()
    pose_msg.header.stamp = stamp
    pose_msg.header.frame_id = frame_id
    pose_msg.pose.pose.position.x = robot_x
    pose_msg.pose.pose.position.y = robot_y
    pose_msg.pose.pose.position.z = robot_z
    pose_msg.pose.pose.orientation.x = robot_quat[0]
    pose_msg.pose.pose.orientation.y = robot_quat[1]
    pose_msg.pose.pose.orientation.z = robot_quat[2]
    pose_msg.pose.pose.orientation.w = robot_quat[3]
    pose_pub.publish(pose_msg)
    # serial_handler.send_data([robot_x, robot_y])
    angle = math.degrees(robot_yaw)
    rospy.loginfo(
        f"Published pose: x={robot_x:.3f}, y={robot_y:.3f}, z={robot_z:.3f}, yaw={robot_yaw:.3f}, angle={angle:.3f}"
    )


def odometry_callback(msg: Odometry):
    position = msg.pose.pose.position
    orientation = msg.pose.pose.orientation

    (roll, pitch, yaw) = euler_from_quaternion(
        [orientation.x, orientation.y, orientation.z, orientation.w]
    )
    robot_x = position.x - dx * math.cos(yaw) - dy * math.sin(yaw)
    robot_y = position.y - dx * math.sin(yaw) + dy * math.cos(yaw)
    robot_z = position.z
    robot_yaw = yaw + dyaw

    (robot_roll, robot_pitch, robot_yaw) = (roll, pitch, robot_yaw)
    robot_quat = quaternion_from_euler(robot_roll, robot_pitch, robot_yaw)

    publish_pose(robot_x, robot_y, robot_z, robot_quat, robot_yaw, msg.header.stamp)


def tf_callback(msg: TFMessage):
    if not msg.transforms:
        return
    first_tf = msg.transforms[0]  # 取第一个transform

    position = first_tf.transform.translation
    orientation = first_tf.transform.rotation

    (roll, pitch, yaw) = euler_from_quaternion(
        [orientation.x, orientation.y, orientation.z, orientation.w]
    )
    robot_x = position.x - dx * math.cos(yaw) - dy * math.sin(yaw)
    robot_y = position.y - dx * math.sin(yaw) + dy * math.cos(yaw)
    robot_z = position.z
    robot_yaw = yaw + dyaw

    (robot_roll, robot_pitch, robot_yaw) = (roll, pitch, robot_yaw)
    robot_quat = quaternion_from_euler(robot_roll, robot_pitch, robot_yaw)

    publish_pose(
        robot_x, robot_y, robot_z, robot_quat, robot_yaw, first_tf.header.stamp
    )


def listen():
    global pose_pub
    rospy.init_node("dynamic_tf_node")
    rospy.loginfo("dynamic_tf_node started")

    pose_pub = rospy.Publisher("/robot_pose", Odometry, queue_size=10)

    rospy.Subscriber("/aft_mapped_to_init", Odometry, odometry_callback)
    rospy.Subscriber("/tf", TFMessage, tf_callback)

    rospy.spin()


if __name__ == "__main__":
    try:
        listen()
    finally:
        serial_handler.close_port()
        rospy.loginfo("Serial port closed.")
