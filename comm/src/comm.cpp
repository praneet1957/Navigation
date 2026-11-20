#include "comm.h"

std::shared_ptr<Comm> Comm::comm_instance_ = nullptr;


Comm::Comm() : rclcpp::Node("comm") {
    init();
}

void Comm::init() {
    parameters_ = Parameter::getInstance();
    startSubscriptions();
    startPublishers();
}

void Comm::startPublishers() {
    // Reliable, depth 1: only the latest command matters, but it must not be dropped.
    cmd_vel_pub_ = create_publisher<geometry_msgs::msg::TwistStamped>(
        parameters_->getCmdVelTopic(), rclcpp::QoS(1).reliable());
}

void Comm::publishVelocity(float linear_velocity, float angular_velocity) {
    geometry_msgs::msg::TwistStamped msg;
    msg.header.stamp = now();
    msg.header.frame_id = parameters_->getCmdVelFrame();
    msg.twist.linear.x  = linear_velocity;
    msg.twist.angular.z = angular_velocity;
    cmd_vel_pub_->publish(msg);
}

void Comm::startSubscriptions() {
    pointcloud_sub_ = create_subscription<sensor_msgs::msg::PointCloud2>(
        parameters_->getPointCloudTopic(), rclcpp::SensorDataQoS(),
        [this](sensor_msgs::msg::PointCloud2::ConstSharedPtr cloud) {
            pointCloudCallback(cloud);
        });

    odometry_sub_ = create_subscription<nav_msgs::msg::Odometry>( parameters_->getOdometryTopic(), rclcpp::SensorDataQoS(),
        [this](nav_msgs::msg::Odometry::ConstSharedPtr odom) {
            odometryCallback(odom);
        });

    imu_sub_ = create_subscription<sensor_msgs::msg::Imu>( parameters_->getIMUTopic(), rclcpp::SensorDataQoS(),
        [this](sensor_msgs::msg::Imu::ConstSharedPtr imu) {
            imuCallback(imu);
        });

    goal_sub_ = create_subscription<geometry_msgs::msg::PoseStamped>( parameters_->getGoalTopic(), rclcpp::SensorDataQoS(),
        [this](geometry_msgs::msg::PoseStamped::ConstSharedPtr goal) {
            goalCallback(goal);
        });
}

void Comm::pointCloudCallback(sensor_msgs::msg::PointCloud2::ConstSharedPtr cloud) {
    // Preserve the sensor frame, timestamp, fields and invalid returns.
    // The mapper must reject non-finite XYZ coordinates before integration.
    std::lock_guard<std::mutex> lock(pointcloud_mutex_);
    pointcloud_ = cloud;
    // std::cout << "Received point cloud with " << cloud->width * cloud->height << " points." << std::endl;
}

void Comm::odometryCallback(nav_msgs::msg::Odometry::ConstSharedPtr odom) {
    // Implement odometry callback logic here
    std::lock_guard<std::mutex> lock(odometry_mutex_);
    odometry_ = odom;
    // std::cout << "Received odometry with position: (" << odom->pose.pose.position.x << ", "
            //   << odom->pose.pose.position.y << ", " << odom->pose.pose.position.z << ")" << std::endl;
}


void Comm::imuCallback(sensor_msgs::msg::Imu::ConstSharedPtr imu) {
    // Implement IMU callback logic here
    std::lock_guard<std::mutex> lock(imu_mutex_);
    imu_ = imu;
    // std::cout << "Received IMU with orientation: (" << imu->orientation.x << ", "
            //   << imu->orientation.y << ", " << imu->orientation.z << ", "
            //   << imu->orientation.w << ")" << std::endl;
}

void Comm::goalCallback(geometry_msgs::msg::PoseStamped::ConstSharedPtr goal) {
    std::lock_guard<std::mutex> lock(goal_mutex_);
    goal_ = goal;
    // std::cout << "Received goal with position: (" << goal->pose.position.x << ", "
    //           << goal->pose.position.y << ", " << goal->pose.position.z << ")" << std::endl;
}

sensor_msgs::msg::PointCloud2::ConstSharedPtr Comm::getPointCloud() const {
    std::lock_guard<std::mutex> lock(pointcloud_mutex_);
    return pointcloud_;
}

nav_msgs::msg::Odometry::ConstSharedPtr Comm::getOdometry() const {
    std::lock_guard<std::mutex> lock(odometry_mutex_);
    return odometry_;
}

geometry_msgs::msg::PoseStamped::ConstSharedPtr Comm::getGoal() const {
    std::lock_guard<std::mutex> lock(goal_mutex_);
    return goal_;
}
