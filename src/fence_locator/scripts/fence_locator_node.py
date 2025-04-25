#!/usr/bin/env python3
# -*- coding: utf-8 -*-

import rospy
import numpy as np
import math
from sensor_msgs.msg import PointCloud2
import sensor_msgs.point_cloud2 as pc2
from geometry_msgs.msg import PointStamped
# Optional: Use ros_numpy for potentially easier conversion
# try:
#     import ros_numpy
# except ImportError:
#     rospy.logerr("ros_numpy not found. Please install it: sudo apt-get install ros-$ROS_DISTRO-ros-numpy")
#     exit(1)

class FenceLocatorNode:
    def __init__(self):
        rospy.init_node('fence_locator_node', anonymous=True)
        rospy.loginfo("Starting Fence Locator Node...")

        # --- Load Parameters ---
        # Map boundaries (in the target frame, e.g., 'map')
        self.map_x_min = rospy.get_param('~map/x_min', 0.0)
        self.map_x_max = rospy.get_param('~map/x_max', 10.0)
        self.map_y_min = rospy.get_param('~map/y_min', 0.0)
        self.map_y_max = rospy.get_param('~map/y_max', 8.0)
        rospy.loginfo(f"Map Boundaries (X: [{self.map_x_min}, {self.map_x_max}], Y: [{self.map_y_min}, {self.map_y_max}])")

        # Filtering parameters
        self.min_dist_thresh = rospy.get_param('~filter/min_distance', 0.3)
        self.max_dist_thresh = rospy.get_param('~filter/max_distance', 15.0)
        self.min_height_thresh = rospy.get_param('~filter/min_height', 0.1)
        self.max_height_thresh = rospy.get_param('~filter/max_height', 2.0)
        self.min_points_per_segment = rospy.get_param('~estimation/min_points_per_segment', 20)
        rospy.loginfo(f"Filter Params: Dist=[{self.min_dist_thresh}, {self.max_dist_thresh}], Height=[{self.min_height_thresh}, {self.max_height_thresh}]")
        rospy.loginfo(f"Estimation Param: Min Points/Segment={self.min_points_per_segment}")

        # Topics
        self.pointcloud_topic = rospy.get_param('~topics/pointcloud_in', '/livox/lidar')
        self.position_topic = rospy.get_param('~topics/position_out', '/estimated_fence_position')
        self.target_frame_id = rospy.get_param('~output_frame_id', 'map') # Frame for the published position

        # LiDAR Coordinate System Assumption (relative to its own frame)
        # X: Forward, Y: Left, Z: Up
        # Alignment Assumption: LiDAR X-axis aligns with Map Y-axis (positive), LiDAR Y-axis aligns with Map X-axis (negative) when robot is at 0 rotation in map frame.

        # --- Publisher ---
        self.position_pub = rospy.Publisher(self.position_topic, PointStamped, queue_size=10)
        rospy.loginfo(f"Publishing estimated position to: {self.position_topic} in frame '{self.target_frame_id}'")

        # --- Subscriber ---
        self.pc_sub = rospy.Subscriber(self.pointcloud_topic, PointCloud2, self.pointcloud_callback, queue_size=1)
        rospy.loginfo(f"Subscribing to point cloud topic: {self.pointcloud_topic}")

        rospy.loginfo("Fence Locator Node Initialized.")

    def pointcloud_callback(self, msg):
        """Processes incoming PointCloud2 messages."""
        rospy.logdebug(f"Received point cloud message with {msg.height * msg.width} points.")
        try:
            # Convert PointCloud2 to NumPy array (Nx3 for x, y, z)
            # Using sensor_msgs.point_cloud2
            gen = pc2.read_points(msg, field_names=("x", "y", "z"), skip_nans=True)
            point_list = list(gen)

            if not point_list:
                rospy.logwarn_throttle(10.0, "Received empty point cloud after filtering NaNs.")
                return

            raw_points = np.array(point_list, dtype=np.float32)

            # --- Alternative using ros_numpy (often simpler if available) ---
            # pc_data = ros_numpy.numpify(msg)
            # raw_points = np.zeros((pc_data.shape[0], 3))
            # raw_points[:,0] = pc_data['x']
            # raw_points[:,1] = pc_data['y']
            # raw_points[:,2] = pc_data['z']
            # # Filter out NaNs that might be present
            # raw_points = raw_points[~np.isnan(raw_points).any(axis=1)]
            # ---------------------------------------------------------------

            rospy.logdebug(f"Converted to NumPy array with shape: {raw_points.shape}")
            if raw_points.shape[0] == 0:
                 rospy.logwarn_throttle(10.0, "Point cloud is empty after conversion/NaN filtering.")
                 return

            # 1. Filter Points
            filtered_points = self.filter_points(raw_points)

            # 2. Estimate Position
            estimated_position = self.estimate_position_from_scan(filtered_points)

            # 3. Publish Result
            if estimated_position is not None:
                est_x, est_y = estimated_position
                if est_x is not None and est_y is not None:
                    rospy.loginfo_throttle(1.0, f"Estimated Position (X, Y): ({est_x:.2f}, {est_y:.2f})") # Throttle verbose output

                    pos_msg = PointStamped()
                    pos_msg.header.stamp = rospy.Time.now() # Or use msg.header.stamp from input cloud
                    pos_msg.header.frame_id = self.target_frame_id
                    pos_msg.point.x = est_x
                    pos_msg.point.y = est_y
                    pos_msg.point.z = 0.0 # Assuming 2D position

                    self.position_pub.publish(pos_msg)
                else:
                    rospy.logwarn_throttle(5.0, f"Could only estimate partial position: X={est_x}, Y={est_y}")
            else:
                rospy.logwarn_throttle(5.0, "Failed to estimate position from current scan.")

        except Exception as e:
            rospy.logerr(f"Error processing point cloud: {e}", exc_info=True) # Add traceback

    def filter_points(self, points):
        """Filters point cloud based on distance and height."""
        if points is None or points.shape[0] == 0:
            return np.empty((0, 3))

        distances_xy = np.linalg.norm(points[:, :2], axis=1)

        valid_indices = (
            (distances_xy > self.min_dist_thresh) &
            (distances_xy < self.max_dist_thresh) &
            (points[:, 2] > self.min_height_thresh) &
            (points[:, 2] < self.max_height_thresh)
        )
        filtered = points[valid_indices]
        rospy.logdebug(f"Filtering: {points.shape[0]} -> {filtered.shape[0]} points")
        return filtered

    def estimate_position_from_scan(self, points):
        """Estimates LiDAR position (x, y) based on points and map boundaries."""
        if points is None or points.shape[0] < self.min_points_per_segment * 2:
            rospy.logdebug("Not enough points after filtering to estimate position.")
            return None

        # --- Segmentation based on angle in LiDAR frame (X-fwd, Y-left) ---
        angles = np.arctan2(points[:, 1], points[:, 0]) # [-pi, pi]

        front_mask = (angles >= -np.pi / 4) & (angles < np.pi / 4)
        left_mask  = (angles >=  np.pi / 4) & (angles < 3 * np.pi / 4)
        back_mask  = (angles >=  3 * np.pi / 4) | (angles < -3 * np.pi / 4)
        right_mask = (angles >= -3 * np.pi / 4) & (angles < -np.pi / 4)

        points_front = points[front_mask]
        points_left  = points[left_mask]
        points_back  = points[back_mask]
        points_right = points[right_mask]

        rospy.logdebug(f"Segment Points: F={points_front.shape[0]}, L={points_left.shape[0]}, "
                      f"B={points_back.shape[0]}, R={points_right.shape[0]}")

        # --- Calculate distances using median ---
        dist_front, dist_back, dist_left, dist_right = None, None, None, None
        estimates_x = []
        estimates_y = []

        # Front -> Map Y Max
        if points_front.shape[0] >= self.min_points_per_segment:
            dist_front = np.median(points_front[:, 0]) # Median X coord
            if dist_front > 0:
                y_est = self.map_y_max - dist_front
                estimates_y.append(y_est)
                rospy.logdebug(f"  Dist Front (median x): {dist_front:.2f}m -> Y_est: {y_est:.2f}")

        # Back -> Map Y Min
        if points_back.shape[0] >= self.min_points_per_segment:
            dist_back = np.median(np.abs(points_back[:, 0])) # Median |X| coord
            if dist_back > 0:
                y_est = self.map_y_min + dist_back
                estimates_y.append(y_est)
                rospy.logdebug(f"  Dist Back (median |x|): {dist_back:.2f}m -> Y_est: {y_est:.2f}")

        # Left -> Map X Min
        if points_left.shape[0] >= self.min_points_per_segment:
            dist_left = np.median(points_left[:, 1]) # Median Y coord
            if dist_left > 0:
                x_est = self.map_x_min + dist_left
                estimates_x.append(x_est)
                rospy.logdebug(f"  Dist Left (median y): {dist_left:.2f}m -> X_est: {x_est:.2f}")

        # Right -> Map X Max
        if points_right.shape[0] >= self.min_points_per_segment:
            dist_right = np.median(np.abs(points_right[:, 1])) # Median |Y| coord
            if dist_right > 0:
                x_est = self.map_x_max - dist_right
                estimates_x.append(x_est)
                rospy.logdebug(f"  Dist Right (median |y|): {dist_right:.2f}m -> X_est: {x_est:.2f}")

        # --- Combine estimates ---
        final_x, final_y = None, None
        if len(estimates_x) > 0:
            final_x = np.mean(estimates_x)
            if len(estimates_x) == 1: rospy.logdebug("Warning: X estimate based on single direction.")
        else:
             rospy.logdebug("Warning: Could not estimate X coordinate.")

        if len(estimates_y) > 0:
            final_y = np.mean(estimates_y)
            if len(estimates_y) == 1: rospy.logdebug("Warning: Y estimate based on single direction.")
        else:
             rospy.logdebug("Warning: Could not estimate Y coordinate.")

        if final_x is not None or final_y is not None:
            return (final_x, final_y)
        else:
            return None

if __name__ == '__main__':
    try:
        node = FenceLocatorNode()
        rospy.spin()
    except rospy.ROSInterruptException:
        rospy.loginfo("Fence Locator Node shutting down.")
    except Exception as e:
         rospy.logfatal(f"Unhandled exception in main loop: {e}", exc_info=True)