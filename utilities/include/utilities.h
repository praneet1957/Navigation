#ifndef UTILS
#define UTILS
#include <Eigen/Dense>
#include <nav_msgs/msg/odometry.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <cmath>
#include <cstring>
#include <stdexcept>
#include <vector>
#include <unordered_set>


using Point3D = Eigen::Vector3f;
using Vec3D = Eigen::Vector3f;
using Voxel3D = Eigen::Vector3i;
using Quaternion = Eigen::Quaternionf;
using Transformation = Eigen::Matrix4f;
using VoxelIndex = int;


inline int sign(float x) {
    return (x > 0) - (x < 0);
}


void pointCloudToVector(const sensor_msgs::msg::PointCloud2::ConstSharedPtr& cloud, std::vector<Point3D>& points);

void odometryToPose(const nav_msgs::msg::Odometry::ConstSharedPtr& odom, Transformation& transform);

void poseStampedToPose(const geometry_msgs::msg::PoseStamped::ConstSharedPtr& pose_stamped, Point3D& position, Quaternion& attitude);     

#endif