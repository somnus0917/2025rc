import rospy
from nav_msgs.msg import Odometry
from tf2_msgs.msg import TFMessage
from tf.transformations import euler_from_quaternion, quaternion_from_euler
import math
import numpy as np

world_pose_pub = None
self_offset = {"x": 0.0, "y": 0.3, "z": 0.0, "yaw_degree": -90.0}

world_static_offset = {"x": 0.36, "y": 7.8, "yaw_degree": 0.0}


def publish_pose(robot_x, robot_y, robot_z, robot_quat, stamp, frame_id="robot2world"):
    global world_pose_pub
    pose_world_msg = Odometry()
    pose_world_msg.header.stamp = stamp
    pose_world_msg.header.frame_id = frame_id
    pose_world_msg.pose.pose.position.x = robot_x + world_static_offset["x"]
    pose_world_msg.pose.pose.position.y = robot_y + world_static_offset["y"]
    pose_world_msg.pose.pose.position.z = robot_z
    pose_world_msg.pose.pose.orientation.x = robot_quat[0]
    pose_world_msg.pose.pose.orientation.y = robot_quat[1]
    pose_world_msg.pose.pose.orientation.z = robot_quat[2]
    pose_world_msg.pose.pose.orientation.w = robot_quat[3]
    world_pose_pub.publish(pose_world_msg)


def odometry_callback(msg: Odometry):
    position = msg.pose.pose.position
    orientation = msg.pose.pose.orientation

    (roll, pitch, yaw) = euler_from_quaternion(
        [orientation.x, orientation.y, orientation.z, orientation.w]
    )
    origin_position = np.array([position.x, position.y, position.z])

    x_car = -position.y + self_offset["x"] * math.cos(math.pi / 2 + yaw)
    y_car = position.x + self_offset["y"] * math.sin(math.pi / 2 + yaw)

    x_self = x_car - self_offset["x"]
    y_self = y_car - self_offset["y"]

    (robot_roll, robot_pitch, robot_yaw) = (roll, pitch, yaw)
    x_self2world = x_self + world_static_offset["x"]
    y_self2world = y_self + world_static_offset["y"]
    (robot2world_roll, robot2world_pitch, robot2world_yaw) = (
        robot_roll,
        robot_pitch,
        robot_yaw + math.radians(world_static_offset["yaw_degree"]),
    )

    robot2world_quat = quaternion_from_euler(
        robot2world_roll, robot2world_pitch, robot2world_yaw
    )

    # rospy.loginfo(
    #     f"当前位置 x={x_self2world:.3f}, y={y_self2world:.3f}, yaw={math.degrees(robot2world_yaw):.3f}"
    # )

    publish_pose(
        x_self2world, y_self2world, 0, robot2world_quat, robot_yaw, msg.header.stamp
    )


def listen():
    global world_pose_pub
    rospy.init_node("dynamic_tf_node")
    rospy.loginfo("dynamic_tf_node started")

    world_pose_pub = rospy.Publisher("/robot_pose_world", Odometry, queue_size=10)

    rospy.Subscriber("/aft_mapped_to_init", Odometry, odometry_callback)
    # rospy.Subscriber("/tf", TFMessage, tf_callback)

    rospy.spin()


if __name__ == "__main__":
    try:
        listen()
    finally:
        rospy.loginfo("Serial port closed.")
