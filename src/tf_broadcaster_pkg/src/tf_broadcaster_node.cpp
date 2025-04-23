#include <ros/ros.h>
#include <tf2_ros/static_transform_broadcaster.h>
#include <tf2_ros/transform_broadcaster.h>
#include <geometry_msgs/TransformStamped.h>
#include <tf2/LinearMath/Quaternion.h>
#include <cmath> // For M_PI, sin, cos

int main(int argc, char** argv) {
    ros::init(argc, argv, "tf_broadcaster_node");
    ros::NodeHandle nh;
    ros::NodeHandle private_nh("~"); // Private NodeHandle for parameters

    ROS_INFO("Starting TF Broadcaster Node");

    // --- Parameters for Static Transforms (Sensor Offsets) ---
    double lidar_offset_x, lidar_offset_y, lidar_offset_z, lidar_offset_roll, lidar_offset_pitch, lidar_offset_yaw;
    double imu_offset_x, imu_offset_y, imu_offset_z, imu_offset_roll, imu_offset_pitch, imu_offset_yaw;

    private_nh.param<double>("lidar_offset/x", lidar_offset_x, 0.1); // Example: Lidar 10cm forward
    private_nh.param<double>("lidar_offset/y", lidar_offset_y, 0.0);
    private_nh.param<double>("lidar_offset/z", lidar_offset_z, 0.2); // Example: Lidar 20cm up
    private_nh.param<double>("lidar_offset/roll", lidar_offset_roll, 0.0); // In radians
    private_nh.param<double>("lidar_offset/pitch", lidar_offset_pitch, 0.0);
    private_nh.param<double>("lidar_offset/yaw", lidar_offset_yaw, 0.0);

    private_nh.param<double>("imu_offset/x", imu_offset_x, 0.0);
    private_nh.param<double>("imu_offset/y", imu_offset_y, 0.05); // Example: IMU 5cm left
    private_nh.param<double>("imu_offset/z", imu_offset_z, 0.1);  // Example: IMU 10cm up
    private_nh.param<double>("imu_offset/roll", imu_offset_roll, 0.0);
    private_nh.param<double>("imu_offset/pitch", imu_offset_pitch, 0.0);
    private_nh.param<double>("imu_offset/yaw", imu_offset_yaw, 0.0);

    ROS_INFO("LiDAR Offset (base_link -> lidar_link): x=%.2f, y=%.2f, z=%.2f, R=%.2f, P=%.2f, Y=%.2f",
             lidar_offset_x, lidar_offset_y, lidar_offset_z, lidar_offset_roll, lidar_offset_pitch, lidar_offset_yaw);
    ROS_INFO("IMU Offset (base_link -> imu_link): x=%.2f, y=%.2f, z=%.2f, R=%.2f, P=%.2f, Y=%.2f",
             imu_offset_x, imu_offset_y, imu_offset_z, imu_offset_roll, imu_offset_pitch, imu_offset_yaw);


    // --- Static Transform Broadcaster ---
    tf2_ros::StaticTransformBroadcaster static_broadcaster;
    std::vector<geometry_msgs::TransformStamped> static_transforms;

    // Transform: base_link -> lidar_link
    geometry_msgs::TransformStamped static_transform_lidar;
    static_transform_lidar.header.stamp = ros::Time::now();
    static_transform_lidar.header.frame_id = "base_link";
    static_transform_lidar.child_frame_id = "lidar_link";
    static_transform_lidar.transform.translation.x = lidar_offset_x;
    static_transform_lidar.transform.translation.y = lidar_offset_y;
    static_transform_lidar.transform.translation.z = lidar_offset_z;
    tf2::Quaternion q_lidar;
    q_lidar.setRPY(lidar_offset_roll, lidar_offset_pitch, lidar_offset_yaw);
    static_transform_lidar.transform.rotation.x = q_lidar.x();
    static_transform_lidar.transform.rotation.y = q_lidar.y();
    static_transform_lidar.transform.rotation.z = q_lidar.z();
    static_transform_lidar.transform.rotation.w = q_lidar.w();
    static_transforms.push_back(static_transform_lidar);

    // Transform: base_link -> imu_link
    geometry_msgs::TransformStamped static_transform_imu;
    static_transform_imu.header.stamp = ros::Time::now();
    static_transform_imu.header.frame_id = "base_link";
    static_transform_imu.child_frame_id = "imu_link";
    static_transform_imu.transform.translation.x = imu_offset_x;
    static_transform_imu.transform.translation.y = imu_offset_y;
    static_transform_imu.transform.translation.z = imu_offset_z;
    tf2::Quaternion q_imu;
    q_imu.setRPY(imu_offset_roll, imu_offset_pitch, imu_offset_yaw);
    static_transform_imu.transform.rotation.x = q_imu.x();
    static_transform_imu.transform.rotation.y = q_imu.y();
    static_transform_imu.transform.rotation.z = q_imu.z();
    static_transform_imu.transform.rotation.w = q_imu.w();
    static_transforms.push_back(static_transform_imu);

    // Publish static transforms
    static_broadcaster.sendTransform(static_transforms);
    ROS_INFO("Published static transforms (base_link -> lidar_link, base_link -> imu_link)");


    // --- Dynamic Transform Broadcaster (Simulating Robot Movement) ---
    tf2_ros::TransformBroadcaster dynamic_broadcaster;
    double publish_rate = 50.0; // Hz for dynamic TF
    double linear_velocity = 0.1; // m/s forward
    double angular_velocity = 0.2; // rad/s turning left

    private_nh.param<double>("dynamic_tf_publish_rate", publish_rate, 50.0);
    private_nh.param<double>("sim_linear_velocity", linear_velocity, 0.1);
    private_nh.param<double>("sim_angular_velocity", angular_velocity, 0.2);

    ROS_INFO("Dynamic TF (world -> base_link) Parameters:");
    ROS_INFO("  publish_rate: %.2f Hz", publish_rate);
    ROS_INFO("  sim_linear_velocity: %.2f m/s", linear_velocity);
    ROS_INFO("  sim_angular_velocity: %.2f rad/s", angular_velocity);

    ros::Rate rate(publish_rate);
    double current_x = 0.0;
    double current_y = 0.0;
    double current_theta = 0.0; // Yaw angle in radians
    ros::Time last_time = ros::Time::now();

    while (ros::ok()) {
        ros::Time current_time = ros::Time::now();
        double dt = (current_time - last_time).toSec();

        // Simple odometry simulation
        double delta_x = linear_velocity * cos(current_theta) * dt;
        double delta_y = linear_velocity * sin(current_theta) * dt;
        double delta_theta = angular_velocity * dt;

        current_x += delta_x;
        current_y += delta_y;
        current_theta += delta_theta;

        // Normalize angle if needed (optional)
        // current_theta = atan2(sin(current_theta), cos(current_theta));

        // Create the dynamic transform message: world -> base_link
        geometry_msgs::TransformStamped dynamic_transform;
        dynamic_transform.header.stamp = current_time;
        dynamic_transform.header.frame_id = "world";    // Parent frame
        dynamic_transform.child_frame_id = "base_link"; // Child frame
        dynamic_transform.transform.translation.x = current_x;
        dynamic_transform.transform.translation.y = current_y;
        dynamic_transform.transform.translation.z = 0.0; // Assume robot moves on a plane

        tf2::Quaternion q_dynamic;
        q_dynamic.setRPY(0, 0, current_theta); // Roll, Pitch, Yaw
        dynamic_transform.transform.rotation.x = q_dynamic.x();
        dynamic_transform.transform.rotation.y = q_dynamic.y();
        dynamic_transform.transform.rotation.z = q_dynamic.z();
        dynamic_transform.transform.rotation.w = q_dynamic.w();

        // Publish the dynamic transform
        dynamic_broadcaster.sendTransform(dynamic_transform);

        last_time = current_time;
        ros::spinOnce(); // Not strictly necessary here unless subscribing
        rate.sleep();
    }

    return 0;
}