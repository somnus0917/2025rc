#!/usr/bin/env python3
import rospy
from std_msgs.msg import String


def talker():
    # 初始化 ROS 节点
    rospy.init_node("talker", anonymous=True)
    # 创建一个发布者，发布到 "chatter" 主题
    pub = rospy.Publisher("chatter", String, queue_size=10)
    rate = rospy.Rate(1)  # 设置发布频率为 1Hz

    while not rospy.is_shutdown():
        hello_str = "Hello ROS, %s" % rospy.get_time()
        rospy.loginfo(hello_str)
        pub.publish(hello_str)  # 发布消息
        rate.sleep()


if __name__ == "__main__":
    try:
        talker()
    except rospy.ROSInterruptException:
        pass
