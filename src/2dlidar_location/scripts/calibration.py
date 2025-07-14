import rospy
import math
from tf.transformations import euler_from_quaternion
from sensor_msgs.msg import Imu, LaserScan


current_angle_degree = 0


def read_imu(msg: Imu):
    global current_angle, origin_yaw, has_origin
    orientation = msg.orientation
    _, _, yaw = euler_from_quaternion(
        [orientation.x, orientation.y, orientation.z, orientation.w]
    )

    current_angle = -math.degrees(yaw)
