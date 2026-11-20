#include "utilities.h"

void pointCloudToVector(const sensor_msgs::msg::PointCloud2::ConstSharedPtr& cloud, std::vector<Point3D>& points) {
    // Clear the points vector
    points.clear();
    if (!cloud || cloud->data.empty()) {
        return;
    }

    // Get the number of points in the point cloud
    size_t num_points = cloud->width * cloud->height;

    // Reserve space in the vector to avoid multiple reallocations
    points.reserve(num_points);

    // Iterate through each point in the point cloud
    // GPT Code -----------------------------------------------------------
    auto fieldOffset = [&](const char* name) {
        for (const auto& field : cloud->fields) {
            if (field.name == name &&
                field.datatype == sensor_msgs::msg::PointField::FLOAT32 &&
                field.count == 1) {
                return field.offset;
            }
        }
        throw std::runtime_error("Missing or incompatible XYZ field");
    };

    const auto offset_x = fieldOffset("x");
    const auto offset_y = fieldOffset("y");
    const auto offset_z = fieldOffset("z");

    for (std::size_t row = 0; row < cloud->height; ++row) {
        for (std::size_t col = 0; col < cloud->width; ++col) {
            const std::size_t base =
                row * cloud->row_step + col * cloud->point_step;

            float x, y, z;
            std::memcpy(&x, cloud->data.data() + base + offset_x, sizeof(float));
            std::memcpy(&y, cloud->data.data() + base + offset_y, sizeof(float));
            std::memcpy(&z, cloud->data.data() + base + offset_z, sizeof(float));

            if (std::isfinite(x) &&
                std::isfinite(y) &&
                std::isfinite(z)) {
                points.emplace_back(x, y, z);
            }
        }
    }
    // --------------------------------------------------------------------
}



void odometryToTwist(
    const nav_msgs::msg::Odometry::ConstSharedPtr& odom,
    Twist& twist)
{
    if (!odom) {
        throw std::runtime_error("Odometry message is null");
    }

    const auto& linear  = odom->twist.twist.linear;
    const auto& angular = odom->twist.twist.angular;
    twist << static_cast<float>(linear.x),  static_cast<float>(linear.y),  static_cast<float>(linear.z),
             static_cast<float>(angular.x), static_cast<float>(angular.y), static_cast<float>(angular.z);

    if (!twist.allFinite()) {
        throw std::runtime_error("Invalid odometry twist");
    }
}

void odometryToPose(
    const nav_msgs::msg::Odometry::ConstSharedPtr& odom,
    Transformation& transform)
{
    if (!odom) {
        throw std::runtime_error("Odometry message is null");
    }

    const auto& position = odom->pose.pose.position;
    const auto& orientation = odom->pose.pose.orientation;

    // Eigen constructor order: w, x, y, z.
    Eigen::Quaterniond q(
        orientation.w,
        orientation.x,
        orientation.y,
        orientation.z);

    const double norm = q.norm();
    if (!q.coeffs().allFinite() ||
        !std::isfinite(norm) || norm < 1e-12) {
        throw std::runtime_error("Invalid odometry quaternion");
    }

    if (!std::isfinite(position.x) ||
        !std::isfinite(position.y) ||
        !std::isfinite(position.z)) {
        throw std::runtime_error("Invalid odometry position");
    }

    q.normalize();

    using Scalar = Transformation::Scalar;

    transform = Transformation::Identity();
    transform.block<3, 3>(0, 0) =
        q.toRotationMatrix().cast<Scalar>();

    transform(0, 3) = static_cast<Scalar>(position.x);
    transform(1, 3) = static_cast<Scalar>(position.y);
    transform(2, 3) = static_cast<Scalar>(position.z);
}

void poseStampedToPose(
    const geometry_msgs::msg::PoseStamped::ConstSharedPtr& pose_stamped,
     Point3D& position, Quaternion& attitude)
{
    if (!pose_stamped) {
        throw std::runtime_error("PoseStamped message is null");
    }

    const auto& pos = pose_stamped->pose.position;
    const auto& ori = pose_stamped->pose.orientation;   

    position = Point3D(pos.x, pos.y, pos.z);
    attitude = Quaternion(ori.w, ori.x, ori.y, ori.z);  
}