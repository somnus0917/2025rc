#!/usr/bin/env python3
import rospy
from std_msgs.msg import String


def callback(data):
    rospy.loginfo("I heard: %s", data.data)


def listener():
    # 初始化 ROS 节点
    rospy.init_node("listener", anonymous=True)
    # 创建一个订阅者，订阅 "chatter" 主题
    rospy.Subscriber("chatter", String, callback)
    rospy.spin()  # 保持节点运行


if __name__ == "__main__":
    listener()
