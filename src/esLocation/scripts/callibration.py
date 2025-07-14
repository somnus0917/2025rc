import rospy
from sensor_msgs.msg import LaserScan
from visualization_msgs.msg import Marker
from geometry_msgs.msg import Point
import numpy as np
from sklearn.linear_model import RANSACRegressor
import math
import matplotlib.pyplot as plt


class callibration:
    def __init__(self):
        self.targetAngle = {"back": 0, "left": 90, "front": 180, "right": -90}
        self.angleOffset = 51
        self.sub = rospy.Subscriber("/scan", LaserScan, self.filter_laser_callback)
        self.pub_Maker = rospy.Publisher("/RANSACline", Marker, queue_size=1)
        self.filterMin = 0.2
        self.final_lines = []


    def filter_laser_callback(self, msg:LaserScan):
        """
        过滤掉距离过近的点云
        """
        angles =np.arange(msg.angle_min, msg.angle_max, msg.angle_increment)
        ranges = np.array(msg.ranges)

        # 过滤掉infinite和过近点
        valid_mask = np.isfinite(ranges) & (ranges >self.filterMin)
        angles = angles[valid_mask]
        ranges = ranges[valid_mask]
        
        #转换笛卡尔坐标系
        x = ranges * np.cos(angles)
        y = ranges * np.sin(angles)
        points = np.vstack((x,y)).T
        self.final_lines = self.fit_two_orthogonal_lines(points)
        self.final_lines = self.fit_two_orthogonal_lines(points)
        if self.final_lines is not None:
            rospy.loginfo("Fitted two orthogonal lines.")
            self.publish_lines(self.final_lines, points)

            # 计算雷达到两条直线的垂直距离
            for idx, (slope, intercept, _) in enumerate(self.final_lines):
                distance = abs(intercept) / math.sqrt(slope**2 + 1)
                rospy.loginfo(f"Line {idx}: 距离雷达中心的垂直距离为 {distance:.3f} 米")
                # 找出最靠近原点的那条直线（视为“后墙”）
        distances = []
        for slope, intercept, _ in self.final_lines:
            d = abs(intercept) / math.sqrt(slope ** 2 + 1)
            distances.append(d)

        rear_idx = np.argmin(distances)
        rear_line = self.final_lines[rear_idx]

        # 激光参考角度（后方角度），以 degree 设置
        ref_angle_deg = self.targetAngle["back"] + self.angleOffset
        ref_angle_rad = np.deg2rad(ref_angle_deg)
        ref_index = int((ref_angle_rad - msg.angle_min) / msg.angle_increment)

        if 0 <= ref_index < len(msg.ranges):
            ref_range = msg.ranges[ref_index]
            if np.isfinite(ref_range):
                yaw_offset_deg, direction = self.compute_yaw_offset(rear_line, ref_range)
                if yaw_offset_deg is not None:
                    rospy.loginfo(f"估计yaw偏转角: {yaw_offset_deg:.2f}°，方向: {direction}")


        if self.final_lines is not None:
            rospy.loginfo("Fitted two orthogonal lines.")
            self.publish_lines(self.final_lines, points)

    def fit_two_orthogonal_lines(self, points, max_trials=10):
        for trial in range(max_trials):
            best_lines = []
            used_mask = np.ones(len(points), dtype=bool)

            for _ in range(2):
                if used_mask.sum() < 2:
                    break

                current_points = points[used_mask]
                X = current_points[:, 0].reshape(-1, 1)
                y = current_points[:, 1]

                ransac = RANSACRegressor()
                try:
                    ransac.fit(X, y)
                except Exception as e:
                    rospy.logwarn(f"RANSAC fitting failed: {e}")
                    continue

                inlier_mask = ransac.inlier_mask_
                if inlier_mask.sum() < 10:
                    break

                slope = ransac.estimator_.coef_[0]
                intercept = ransac.estimator_.intercept_
                angle = math.atan(slope)

                best_lines.append((slope, intercept, angle))

                used_indices = np.where(used_mask)[0]
                used_mask[used_indices[inlier_mask]] = False

            if len(best_lines) == 2:
                angle_diff = abs(best_lines[0][2] - best_lines[1][2])
                angle_diff = min(angle_diff, np.pi - angle_diff)
                if abs(angle_diff - np.pi/2) < np.deg2rad(15):
                    rospy.loginfo(f"正交直线在第 {trial+1}次找到")
                    return best_lines

        rospy.logwarn(f"经过{max_trials}次尝试还是无法找到目标正交直线")
        return None
    
    def compute_yaw_offset(self, line, laser_distance):
        """
        根据一条直线和某个方向的激光测距，计算yaw偏转角及方向
        :param line: 拟合直线（三元组：slope, intercept, angle）
        :param laser_distance: 该方向的激光测距值
        :return: 偏转角（度）, 偏转方向（'左' / '右'）
        """
        slope, intercept, _ = line
        d = abs(intercept) / math.sqrt(slope ** 2 + 1)

        if laser_distance > d and laser_distance > self.filterMin:
            try:
                delta_rad = math.acos(d / laser_distance)
                delta_deg = np.rad2deg(delta_rad)

                direction = "左" if slope > 0 else "右"
                return delta_deg, direction
            except ValueError:
                rospy.logwarn("acos 输入超出范围，可能是数据异常")
                return None, None
        else:
            rospy.logwarn("激光距离小于垂直距离或无效")
            return None, None

    
    def publish_lines(self, lines, x_range):
        for idx, (slope, intercept, _) in enumerate(lines):
            marker = Marker()
            marker.header.frame_id = "laser" 
            marker.header.stamp = rospy.Time.now()
            marker.ns = "fitted_lines"
            marker.id = idx
            marker.type = Marker.LINE_STRIP
            marker.action = Marker.ADD
            marker.scale.x = 0.03  # 线宽

            # 设置颜色
            if idx == 0:
                marker.color.r = 1.0
                marker.color.g = 0.0
            else:
                marker.color.r = 0.0
                marker.color.g = 1.0
            marker.color.b = 0.0
            marker.color.a = 1.0

            p1 = Point()
            p2 = Point()
            p1.x = x_range[0]
            p1.y = slope * p1.x + intercept
            p1.z = 0.0

            p2.x = x_range[1]
            p2.y = slope * p2.x + intercept
            p2.z = 0.0

            marker.points.append(p1)
            marker.points.append(p2)

            self.pub_Maker.publish(marker)

if __name__=="__main__":
    try:
        callibration()
    except rospy.ROSInterruptException:
        pass