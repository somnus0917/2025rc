import rospy
import tf
import math

current_x=0.0
current_y=0.0
current_theta=0.0

class robot_simulator:

    def __init__(self,publish_rate=50,linear_velocity=0.1,angular_velocity=0.0):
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
        


