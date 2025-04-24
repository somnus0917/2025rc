import rospy
import tf
import math
from nav_msgs.msg import Odometry
from geometry_msgs.msg import Point,Quaternion
from tf.transformations import quaternion_from_euler

current_x=0.0
current_y=0.0
current_theta=0.0

class robot_simulator:

    def __init__(self,publish_rate=10,linear_velocity=0.1,angular_velocity=0.0):
        rospy.init_node('robot_simulator')
        self.publish_rate=publish_rate
        self.linear_velocity=linear_velocity
        self.angular_velocity=angular_velocity

        global current_x, current_y, current_theta
        current_x=0.0           #初始化数据
        current_y=0.0
        current_theta=0.0
        self.last_time=rospy.Time.now()

        rospy.loginfo("robot_simulator node started")

    def update(self,dt):
        global current_x, current_y, current_theta

        delta_x=self.linear_velocity*math.cos(current_theta)*dt
        delta_y=self.linear_velocity*math.sin(current_theta)*dt
        delta_theta=self.angular_velocity*dt

        current_x += delta_x
        current_y += delta_y
        current_theta += delta_theta
    
    def publish2topic(self):
        self.topic_type='Odometry'
        
        # rospy.init_node('publish_topic',anonymous=True)
        odom_pub=rospy.Publisher('/simulator/odom',Odometry,queue_size=10)
        rate=rospy.Rate(self.publish_rate)
        while not rospy.is_shutdown():
            odom_msg=Odometry()
            current_time=rospy.Time.now()
            dt=(current_time-self.last_time).to_sec()
            self.update(dt)
            odom_msg.header.stamp=current_time
            odom_msg.header.frame_id='odom'

            odom_msg.pose.pose.position=Point(current_x,current_y,0.0)
            odom_msg.pose.pose.orientation=Quaternion(*quaternion_from_euler(0,0,current_theta))
            odom_msg.twist.twist.linear.x=self.linear_velocity
            odom_msg.twist.twist.angular.z=self.angular_velocity

            odom_pub.publish(odom_msg)
            rate.sleep()

        




if __name__=='__main__':
    try:
        test=robot_simulator()
        test.publish2topic()

    except rospy.ROSInterruptException:
        pass