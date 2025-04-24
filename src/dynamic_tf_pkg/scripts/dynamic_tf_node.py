import rospy
from nav_msgs.msg import Odometry
from tf.transformations import euler_from_quaternion, quaternion_from_euler
import math
import geometry_msgs.msg
import tf2_ros

dx = 0.0            #单位跟发布出来的节点单位一样。
dy = 0.0            
dz = 0.0
dyaw = 0.0


def odometry_callback(msg:Odometry):
    br=tf2_ros.TransformBroadcaster()
    position = msg.pose.pose.position
    orientation = msg.pose.pose.orientation

    (roll,pitch,yaw) = euler_from_quaternion([orientation.x,orientation.y,orientation.z,orientation.w])
    robot_x= position.x - dx * math.cos(yaw) - dy * math.sin(yaw)
    robot_y= position.y + dx * math.sin(yaw) - dy * math.cos(yaw)     
    robot_z= position.z                                             #  认为z轴方向不变
    robot_yaw= yaw                          #很可能不准，但是不影响
    (robot_roll, robot_pitch, robot_yaw) = (roll, pitch, yaw + dyaw)
    robot_quat = quaternion_from_euler(robot_roll, robot_pitch, robot_yaw)
    t=geometry_msgs.msg.TransformStamped()
    t.header.stamp = rospy.Time.now()
    t.header.frame_id = 'odom'
    t.child_frame_id = 'base_link'
    t.transform.translation.x = robot_x
    t.transform.translation.y = robot_y
    t.transform.translation.z = robot_z
    t.transform.rotation.x = robot_quat[0]
    t.transform.rotation.y = robot_quat[1]
    t.transform.rotation.z = robot_quat[2]
    t.transform.rotation.w = robot_quat[3]

    br.sendTransform(t)

def listen():
    rospy.init_node('dynamic_tf_node')
    rospy.loginfo("dynamic_tf_node started")
    rospy.Subscriber('/simulator/odom', Odometry, odometry_callback)
    rospy.spin()

if __name__ == '__main__':
    listen()





