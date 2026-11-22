#ifndef COMM_H
#define COMM_H

#include <string>
#include <memory>
#include <mutex>
#include <deque>

#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/twist_stamped.hpp>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <tf2_ros/transform_broadcaster.h>
#include "parameters.h"
#include "utilities.h"
#include "EKF.h"

class Comm : public rclcpp::Node {
public:
    Comm();  

    ~Comm() override = default;

    void startSubscriptions();
    
    static std::shared_ptr<Comm> getInstance() {
        if (!comm_instance_) {
            comm_instance_ = std::make_shared<Comm>();
        }
        return comm_instance_;
    }

    sensor_msgs::msg::PointCloud2::ConstSharedPtr getPointCloud() const;

    nav_msgs::msg::Odometry::ConstSharedPtr getOdometry() const;

    geometry_msgs::msg::PoseStamped::ConstSharedPtr getGoal() const;

    // Body-frame command: linear x (m/s) and yaw rate (rad/s).
    void publishVelocity(float linear_velocity, float angular_velocity);

    // Publishes the EKF estimate on /odom_corrected and broadcasts TF odom_corrected -> odom,
    // computed from the EKF pose and the wheel-odometry pose, so the robot model in RViz
    // (odom -> base_footprint from Gazebo) lands at the EKF pose.
    void publishCorrectedOdometry(const Transformation& world_T_robot, const Twist& robot_twist,
                                  const nav_msgs::msg::Odometry::ConstSharedPtr& wheel_odometry);

    // bool getPoseAt(const rclcpp::Time& t, Transformation& world_T_robot) const;

private:
    rclcpp::Publisher<geometry_msgs::msg::TwistStamped>::SharedPtr cmd_vel_pub_;
    rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr odom_corrected_pub_;
    std::unique_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;

    void startPublishers();

    rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr pointcloud_sub_;
    rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odometry_sub_;
    rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr imu_sub_;
    rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr joint_states_sub_;
    rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr goal_sub_;

    mutable std::mutex pointcloud_mutex_;
    mutable std::mutex odometry_mutex_;
    mutable std::mutex imu_mutex_;
    mutable std::mutex goal_mutex_;
    sensor_msgs::msg::PointCloud2::ConstSharedPtr pointcloud_;
    nav_msgs::msg::Odometry::ConstSharedPtr odometry_;
    sensor_msgs::msg::Imu::ConstSharedPtr imu_;
    geometry_msgs::msg::PoseStamped::ConstSharedPtr goal_;
    std::shared_ptr<Parameter> parameters_;
    static std::shared_ptr<Comm> comm_instance_;
    std::shared_ptr<Estimator> estimator_;

    // Capacity is set from comm.yaml (topics.odom_buffer_size) in init().
    // boost::circular_buffer<nav_msgs::msg::Odometry::ConstSharedPtr> odom_buffer_;

    void init();

    void pointCloudCallback(sensor_msgs::msg::PointCloud2::ConstSharedPtr cloud);

    void odometryCallback(nav_msgs::msg::Odometry::ConstSharedPtr odom);

    void imuCallback(sensor_msgs::msg::Imu::ConstSharedPtr imu);

    // Forwards the left/right wheel speeds (rad/s) to the estimator as encoder measurements.
    void jointStatesCallback(sensor_msgs::msg::JointState::ConstSharedPtr joint_states);

    void goalCallback(geometry_msgs::msg::PoseStamped::ConstSharedPtr goal);


};

#endif 
