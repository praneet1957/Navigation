#include "comm.h"

std::shared_ptr<Comm> Comm::comm_instance_ = nullptr;


Comm::Comm() : rclcpp::Node("comm") {
    init();
}

void Comm::init() {
    parameters_ = Parameter::getInstance();
    // odom_buffer_.set_capacity(parameters_->getOdomBufferSize());   
    estimator_ = EKF::getInstance();
    startSubscriptions();
    startPublishers();

}

void Comm::startPublishers() {
    // Reliable, depth 1: only the latest command matters, but it must not be dropped.
    cmd_vel_pub_ = create_publisher<geometry_msgs::msg::TwistStamped>(
        parameters_->getCmdVelTopic(), rclcpp::QoS(1).reliable());
    odom_corrected_pub_ = create_publisher<nav_msgs::msg::Odometry>(
        parameters_->getCorrectedOdomTopic(), rclcpp::QoS(10));
    tf_broadcaster_ = std::make_unique<tf2_ros::TransformBroadcaster>(*this);
}

void Comm::publishCorrectedOdometry(const Transformation& world_T_robot, const Twist& robot_twist,
                                    const nav_msgs::msg::Odometry::ConstSharedPtr& wheel_odometry) {
    if (!wheel_odometry) return;
    const auto stamp = wheel_odometry->header.stamp;
    const Eigen::Quaternionf q(Eigen::Matrix3f(world_T_robot.block<3, 3>(0, 0)));

    nav_msgs::msg::Odometry msg;
    msg.header.stamp = stamp;
    msg.header.frame_id = parameters_->getCorrectedOdomFrame();
    msg.child_frame_id = wheel_odometry->child_frame_id;
    msg.pose.pose.position.x = world_T_robot(0, 3);
    msg.pose.pose.position.y = world_T_robot(1, 3);
    msg.pose.pose.position.z = world_T_robot(2, 3);
    msg.pose.pose.orientation.x = q.x();
    msg.pose.pose.orientation.y = q.y();
    msg.pose.pose.orientation.z = q.z();
    msg.pose.pose.orientation.w = q.w();
    msg.twist.twist.linear.x  = robot_twist(0);
    msg.twist.twist.linear.y  = robot_twist(1);
    msg.twist.twist.linear.z  = robot_twist(2);
    msg.twist.twist.angular.x = robot_twist(3);
    msg.twist.twist.angular.y = robot_twist(4);
    msg.twist.twist.angular.z = robot_twist(5);
    odom_corrected_pub_->publish(msg);

    // corrected_T_odom = corrected_T_robot * (odom_T_robot)^-1
    Transformation odom_T_robot;
    odometryToPose(wheel_odometry, odom_T_robot);
    const Eigen::Matrix3f R_wheel = odom_T_robot.block<3, 3>(0, 0);
    Transformation robot_T_odom = Transformation::Identity();
    robot_T_odom.block<3, 3>(0, 0) = R_wheel.transpose();
    robot_T_odom.block<3, 1>(0, 3) = -R_wheel.transpose() * odom_T_robot.block<3, 1>(0, 3);
    const Transformation corrected_T_odom = world_T_robot * robot_T_odom;
    const Eigen::Quaternionf qc(Eigen::Matrix3f(corrected_T_odom.block<3, 3>(0, 0)));

    geometry_msgs::msg::TransformStamped tf;
    tf.header.stamp = stamp;
    tf.header.frame_id = parameters_->getCorrectedOdomFrame();
    tf.child_frame_id = wheel_odometry->header.frame_id;   // "odom"
    tf.transform.translation.x = corrected_T_odom(0, 3);
    tf.transform.translation.y = corrected_T_odom(1, 3);
    tf.transform.translation.z = corrected_T_odom(2, 3);
    tf.transform.rotation.x = qc.x();
    tf.transform.rotation.y = qc.y();
    tf.transform.rotation.z = qc.z();
    tf.transform.rotation.w = qc.w();
    tf_broadcaster_->sendTransform(tf);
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

    joint_states_sub_ = create_subscription<sensor_msgs::msg::JointState>( parameters_->getJointStatesTopic(), rclcpp::SensorDataQoS(),
        [this](sensor_msgs::msg::JointState::ConstSharedPtr joint_states) {
            jointStatesCallback(joint_states);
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
    {
        std::lock_guard<std::mutex> lock(odometry_mutex_);
        odometry_ = odom;
    }
    Transformation world_T_robot;
    Twist twist;
    odometryToPose(odom, world_T_robot);
    odometryToTwist(odom, twist);
    const double t = rclcpp::Time(odom->header.stamp).seconds();
    estimator_->processOdometry(world_T_robot, twist, t );
    // odom_buffer_.push_back(odom);
    // std::cout << "Received odometry with position: (" << odom->pose.pose.position.x << ", "
            //   << odom->pose.pose.position.y << ", " << odom->pose.pose.position.z << ")" << std::endl;
}


void Comm::imuCallback(sensor_msgs::msg::Imu::ConstSharedPtr imu) {
    // Implement IMU callback logic here
    {
        std::lock_guard<std::mutex> lock(imu_mutex_);
        imu_ = imu;
    }

    // Gyro yaw rate (rad/s, body z) drives the EKF predict + IMU update at 200 Hz.
    const float wz = static_cast<float>(imu->angular_velocity.z);
    if (!std::isfinite(wz)) return;

    // Sensor stamp (sim time), not arrival time.
    const double t = rclcpp::Time(imu->header.stamp).seconds();
    estimator_->processImu(wz, t);
    // std::cout << "Received IMU with orientation: (" << imu->orientation.x << ", "
            //   << imu->orientation.y << ", " << imu->orientation.z << ", "
            //   << imu->orientation.w << ")" << std::endl;
}

void Comm::jointStatesCallback(sensor_msgs::msg::JointState::ConstSharedPtr joint_states) {
    // Look the wheels up by name: the joint order in the message is not guaranteed.
    int left = -1;
    int right = -1;
    for (std::size_t i = 0; i < joint_states->name.size(); ++i) {
        if (joint_states->name[i] == parameters_->getLeftWheelJoint())  left  = static_cast<int>(i);
        if (joint_states->name[i] == parameters_->getRightWheelJoint()) right = static_cast<int>(i);
    }

    const int n_vel = static_cast<int>(joint_states->velocity.size());
    if (left < 0 || right < 0 || left >= n_vel || right >= n_vel) {
        RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000,
            "joint_states is missing wheel velocities for '%s' / '%s'",
            parameters_->getLeftWheelJoint().c_str(), parameters_->getRightWheelJoint().c_str());
        return;
    }

    const float wl = static_cast<float>(joint_states->velocity[left]);
    const float wr = static_cast<float>(joint_states->velocity[right]);
    if (!std::isfinite(wl) || !std::isfinite(wr)) return;

    const double t = rclcpp::Time(joint_states->header.stamp).seconds();
    estimator_->processWheelEncoders(wr, wl, t);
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

// bool Comm::getPoseAt(const rclcpp::Time& t, Transformation& world_T_robot) const {
//     std::lock_guard<std::mutex> lock(odometry_mutex_);
//     auto it = std::find_if(odom_buffer_.begin(), odom_buffer_.end(),
//         [&](const auto& m) { 
//             return rclcpp::Time(m->header.stamp) >= t; 
//         }
//     );

//     if (it == odom_buffer_.end() || it == odom_buffer_.begin()) return false; 

//     const auto& m0 = *std::prev(it);
//     const auto& m1 = *it;

//     const double t0 = rclcpp::Time(m0->header.stamp).seconds();
//     const double t1 = rclcpp::Time(m1->header.stamp).seconds();
//     const float a = static_cast<float>((t.seconds() - t0) / std::max(t1 - t0, 1e-9));

//     Transformation world_T_robot_0, world_T_robot_1;
//     odometryToPose(m0, world_T_robot_0);
//     odometryToPose(m1, world_T_robot_1);

//     // Rotation: slerp between the two orientations. Translation: linear.
//     const Eigen::Quaternionf q0(Eigen::Matrix3f(world_T_robot_0.block<3,3>(0,0)));
//     const Eigen::Quaternionf q1(Eigen::Matrix3f(world_T_robot_1.block<3,3>(0,0)));

//     world_T_robot = Transformation::Identity();
//     world_T_robot.block<3,3>(0,0) = q0.slerp(a, q1).toRotationMatrix();
//     world_T_robot.block<3,1>(0,3) = (1.0f - a) * world_T_robot_0.block<3,1>(0,3)
//                                 +         a  * world_T_robot_1.block<3,1>(0,3);
//     return true;

// }
