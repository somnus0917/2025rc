#!/usr/bin/env python3

import rospy
from nav_msgs.msg import Odometry
from tf2_msgs.msg import TFMessage
from tf.transformations import euler_from_quaternion, quaternion_from_euler
import math
from geometry_msgs.msg import PoseStamped
from UART1 import SerialPortHandler
import numpy as np

# serial_handler = SerialPortHandler(
#     port="/dev/ttyUSB0", baudrate=115200, timeout=2
# )  # 修改为端口号
# serial_handler.open_port()


# 直接给出变回原点需要进行的角度,顺时针为正，逆时针为负数
# dx，dy分别代表雷达相对于机器中心的偏移量
# angle_degrees为雷达坐标系相对于机器中心坐标系的偏移角度，右手定则
dx = 0.0  # 偏移量
dy = -0.190
dz = 0.0
relative_degree = -90

pose_pub = None  # 发布器
world_pose_pub = None


world_offect_x = 0.365
world_offect_y = 0.280

# rotation_matrix = np.array(
#     [
#         [math.cos(angle_radians), -math.sin(angle_radians), 0],
#         [math.sin(angle_radians), math.cos(angle_radians), 0],
#         [dx, dy, 1],
#     ]
# )

# # 计算中心点在雷达坐标系中的位置
# x1,y1,_ = np.array([dx,dy,1])


def publish_pose(
    robot_x, robot_y, robot_z, robot_quat, robot_yaw, stamp, frame_id="robot"
):
    global pose_pub, world_pose_pub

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

    pose_world_msg = Odometry()
    pose_world_msg.header.stamp = stamp
    pose_world_msg.header.frame_id = frame_id
    pose_world_msg.pose.pose.position.x = robot_x + world_offect_x
    pose_world_msg.pose.pose.position.y = robot_y + world_offect_y
    pose_world_msg.pose.pose.position.z = robot_z
    pose_world_msg.pose.pose.orientation.x = robot_quat[0]
    pose_world_msg.pose.pose.orientation.y = robot_quat[1]
    pose_world_msg.pose.pose.orientation.z = robot_quat[2]
    pose_world_msg.pose.pose.orientation.w = robot_quat[3]

    pose_pub.publish(pose_msg)
    world_pose_pub.publish(pose_world_msg)
    # serial_handler.send_data([robot_x, robot_y])
    # angle = math.degrees(robot_yaw)
    rospy.loginfo(
     f"Published pose: x={(robot_x + world_offect_x):.3f}, y={(robot_y+world_offect_y):.3f}, z={robot_z:.3f}, yaw={robot_yaw:.3f}"
    )


def odometry_callback(msg: Odometry):
    position = msg.pose.pose.position
    orientation = msg.pose.pose.orientation

    (roll, pitch, yaw) = euler_from_quaternion(
        [orientation.x, orientation.y, orientation.z, orientation.w]
    )

    rospy.loginfo(
     f"雷达原始数据: x={(position.x):.3f}, y={(position.y):.3f}, z={position.z:.3f}, yaw={yaw:.3f}"
    )
    # angle_radians = math.radians(angle_degrees)
    # origin_position = np.array([position.x, position.y, position.z])

    # 计算机器中心相对于初始机器中心的偏移量
    # 1. 计算当前机器中心在雷达坐标系下的位置
    # 2. 将当前机器中心坐标转为以初始机器中心原点的坐标系

    # init_robot_pos_radar = np.array([dy, dx, 1])

    # # 旋转是绕机器中心的旋转

    # trans_matrix = np.array(
    #     [
    #         [math.cos(yaw), math.sin(yaw), 0],
    #         [-math.sin(yaw), math.cos(yaw), 0],
    #         [-init_robot_pos_radar[0], -init_robot_pos_radar[1], 1],
    #     ]
    # ) @ np.array(
    #     [[1, 0, 0], [0, 1, 0], [init_robot_pos_radar[0], init_robot_pos_radar[1], 1]]
    # )

    # moved_matrix = (
    #     np.array([position.x, position.y, 1]) - np.array([0, 0, 1]) @ trans_matrix
    # )
    # moved_robot_pos_radar = init_robot_pos_radar + moved_matrix

    # rospy.loginfo(f"初始中心点在雷达坐标系的位置:{init_robot_pos_radar}")
    # rospy.loginfo(f"旋转后中心点在雷达坐标系的位置:{moved_robot_pos_radar}")

    # relative_radian = math.radians(relative_degree)

    # lidar_to_robot_matrix = np.array(
    #     [
    #         [math.cos(relative_radian), math.sin(relative_radian), 0],
    #         [-math.sin(relative_radian), math.cos(relative_radian), 0],
    #         [dx, dy, 1],
    #     ]
    # )

    # robot_pose = moved_robot_pos_radar @ lidar_to_robot_matrix
    # rotation_matrix = np.array(
    #     [
    #         [math.cos(angle_radians), -math.sin(angle_radians), 0],
    #         [math.sin(angle_radians), math.cos(angle_radians), 0],
    #         [0, 0, 1],
    #     ]
    # )
    # robot_position = origin_position @ rotation_matrix
    x_car = position.y - dy * math.sin(yaw)
    y_car = -position.x + dy * math.cos(yaw) -dy
    # x=x_y*math.sin(angle_radians)-dx
    # y=x_y*math.cos(angle_radians)

    # robot_x = position.x - dx * math.cos(yaw) - dy * math.sin(yaw)
    # robot_y = position.y - dx * math.sin(yaw) + dy * math.cos(yaw
    # robot_z' = position.z
    # robot_x, robot_y, robot_z = robot_position
    # robot_yaw =  math.radians(yaw)
    # rospy.loginfo("x%fy%fyaw%f", robot_pose[0], robot_pose[1], yaw)

    (robot_roll, robot_pitch, robot_yaw) = (roll, pitch, yaw)
    robot_quat = quaternion_from_euler(robot_roll, robot_pitch, robot_yaw)

    rospy.loginfo(
        f"当前位置 x={x_car:.3f}, y={y_car:.3f}, z={0:.3f}, yaw={robot_yaw:.3f}"
    )

    publish_pose(
        x_car, y_car, 0, robot_quat, robot_yaw, msg.header.stamp
    )


# def tf_callback(msg: TFMessage):
#     if not msg.transforms:
#         return


#     first_tf = msg.transforms[0]  # 取第一个transform

#     position = first_tf.transform.translation
#     orientation = first_tf.transform.rotation

#     (roll, pitch, yaw) = euler_from_quaternion(
#         [orientation.x, orientation.y, orientation.z, orientation.w]
#     )
#     robot_x = position.x - dx * math.cos(yaw) - dy * math.sin(yaw)
#     robot_y = position.y - dx * math.sin(yaw) + dy * math.cos(yaw)
#     robot_z = position.z
#     robot_yaw = yaw + angle_degrees

#     (robot_roll, robot_pitch, robot_yaw) = (roll, pitch, robot_yaw)
#     robot_quat = quaternion_from_euler(robot_roll, robot_pitch, robot_yaw)

#     publish_pose(
#         robot_x, robot_y, robot_z, robot_quat, robot_yaw, first_tf.header.stamp
#     )


def listen():
    global pose_pub, world_pose_pub
    rospy.init_node("dynamic_tf_node")
    rospy.loginfo("dynamic_tf_node started")

    pose_pub = rospy.Publisher("/robot_pose", Odometry, queue_size=10)
    world_pose_pub = rospy.Publisher("/robot_pose_world", Odometry, queue_size=10)

    rospy.Subscriber("/aft_mapped_to_init", Odometry, odometry_callback)
    # ospy.Subscriber("/tf", TFMessage, tf_callback)

    rospy.spin()


if __name__ == "__main__":
    try:
        listen()
    finally:
        # serial_handler.close_port()
        rospy.loginfo("Serial port closed.")
