#!/usr/bin/env python3
# coding=utf-8

import rospy
from geometry_msgs.msg import PoseWithCovarianceStamped
import math
import random
from nav_msgs.msg import Odometry  # 添加这个import


def create_test_msg(x, y, yaw_deg):
    msg = Odometry()
    msg.header.stamp = rospy.Time.now()
    msg.header.frame_id = "map"  # 一般是map或odom

    msg.pose.pose.position.x = x
    msg.pose.pose.position.y = y
    msg.pose.pose.position.z = 0.0

    yaw_rad = math.radians(yaw_deg)
    import tf

    q = tf.transformations.quaternion_from_euler(0, 0, yaw_rad)
    msg.pose.pose.orientation.x = q[0]
    msg.pose.pose.orientation.y = q[1]
    msg.pose.pose.orientation.z = q[2]
    msg.pose.pose.orientation.w = q[3]

    return msg


def main():
    rospy.init_node("test_slam_publisher")
    pub = rospy.Publisher(
        "/aft_mapped_to_init", Odometry, queue_size=10
    )
    rate = rospy.Rate(1)  # 每秒发布1次

    x = 0.0
    y = 0.0
    yaw = 0.0

    rospy.loginfo("开始模拟发布SLAM定位数据...")
    while not rospy.is_shutdown():
        # 模拟一个缓慢移动的机器人
        x += 0.1
        y += 0.05
        yaw += 5
        if yaw > 180:
            yaw -= 360

        msg = create_test_msg(x, y, yaw)
        pub.publish(msg)
        rospy.loginfo(f"发布测试定位: x={x:.2f}, y={y:.2f}, yaw={yaw:.2f}")
        rate.sleep()


if __name__ == "__main__":
    try:
        main()
    except rospy.ROSInterruptException:
        pass
