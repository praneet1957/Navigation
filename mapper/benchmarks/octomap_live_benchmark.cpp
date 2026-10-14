#include "castRay.h"
#include "octree.h"
#include "utilities.h"
#include <octomap/OcTree.h>
#include <octomap/Pointcloud.h>
#include <rclcpp/rclcpp.hpp>
#include <algorithm>
#include <chrono>
#include <cmath>
#include <deque>
#include <iostream>
#include <limits>
#include <stdexcept>
#include <thread>

using Clock = std::chrono::steady_clock;
using Cloud = sensor_msgs::msg::PointCloud2;
using Odom = nav_msgs::msg::Odometry;

int main(int argc, char** argv) {
    rclcpp::init(argc, argv);
    int result = 0;
    try {
        auto params = Parameter::getInstance();
        auto node = std::make_shared<rclcpp::Node>("octomap_live_benchmark");
        std::deque<Odom::ConstSharedPtr> odometry;
        Cloud::ConstSharedPtr cloud;
        Odom::ConstSharedPtr pose;
        auto odom_sub = node->create_subscription<Odom>(
            params->getOdometryTopic(), rclcpp::SensorDataQoS(),
            [&](Odom::ConstSharedPtr msg) {
                odometry.push_back(msg);
                if (odometry.size() > 200) odometry.pop_front();
            });
        auto cloud_sub = node->create_subscription<Cloud>(
            params->getPointCloudTopic(), rclcpp::SensorDataQoS(),
            [&](Cloud::ConstSharedPtr msg) {
                if (!cloud) cloud = msg;
            });

        std::cout << "Waiting up to 30 s for cloud/odometry within 20 ms. Keep robot stationary.\n";
        const auto deadline = Clock::now() + std::chrono::seconds(30);
        double pose_delta = 0.0;
        while (rclcpp::ok() && Clock::now() < deadline && !pose) {
            rclcpp::spin_some(node);
            if (cloud && !odometry.empty()) {
                double best = std::numeric_limits<double>::infinity();
                Odom::ConstSharedPtr nearest;
                for (const auto& candidate : odometry) {
                    const double delta = std::abs(
                        (rclcpp::Time(candidate->header.stamp) -
                         rclcpp::Time(cloud->header.stamp)).seconds());
                    if (delta < best) { best = delta; nearest = candidate; }
                }
                if (best <= 0.020) { pose = nearest; pose_delta = best; }
                else if (rclcpp::Time(odometry.back()->header.stamp) >
                         rclcpp::Time(cloud->header.stamp)) cloud.reset();
            }
            if (!pose) std::this_thread::sleep_for(std::chrono::milliseconds(5));
        }
        if (!pose) throw std::runtime_error("No synchronized scan received.");
        // These are the frames used by the current small-house launch/config.
        if (cloud->header.frame_id != "base_scan" ||
            pose->child_frame_id != "base_footprint" || pose->header.frame_id != "odom")
            throw std::runtime_error("Expected base_scan cloud and odom/base_footprint odometry.");

        Transformation world_T_robot;
        odometryToPose(pose, world_T_robot);
        const Transformation world_T_sensor =
            world_T_robot * params->getRobotToLidarTransform();
        const Point3D origin = world_T_sensor.block<3,1>(0,3);
        const float resolution = params->getResolution();
        const int depth = params->getOctreeDepth();
        const float range = params->getRange();
        const float hit = params->getLogOddsOccupied();
        const float miss = params->getLogOddsFree();
        if (!std::isfinite(resolution) || resolution <= 0 || depth < 1 || depth >= 31 ||
            !std::isfinite(range) || range <= 0 || !std::isfinite(hit) ||
            !std::isfinite(miss) || hit <= 0 || miss >= 0 || std::max(hit, -miss) >= 12)
            throw std::runtime_error("Invalid or unsupported benchmark settings.");
        const Point3D center = params->getMapCenterInVoxels().cast<float>() * resolution;
        const float half = std::ldexp(resolution, depth - 1);
        const Point3D lower = (center.array() - half).matrix().cwiseMax(-params->getMapBounds());
        const Point3D upper = (center.array() + half).matrix().cwiseMin(params->getMapBounds());
        auto inside = [&](const Point3D& p) {
            return p.allFinite() && (p.array() >= lower.array()).all() &&
                   (p.array() < upper.array()).all();
        };
        if (!inside(origin)) throw std::runtime_error("Sensor origin outside common map bounds.");
        if (!(params->getStep().array() == 1.0f).all())
            throw std::runtime_error("Benchmark requires unit voxel steps.");

        std::vector<Point3D> sensor_points, points;
        pointCloudToVector(cloud, sensor_points);
        octomap::Pointcloud reference_points;
        for (const auto& p : sensor_points) {
            Point3D world = world_T_sensor.block<3,3>(0,0) * p + origin;
            // Compare only in-range hits; truncation policies currently differ.
            if (!inside(world) || !((world - origin).norm() < range)) continue;
            points.push_back(world);
            reference_points.push_back(world.x(), world.y(), world.z());
        }
        if (points.empty()) throw std::runtime_error("No comparable points in captured scan.");

        CastRay rays;
        Octree custom;
        octomap::OcTree reference(resolution);
        auto probability = [](double l) { return 1.0 / (1.0 + std::exp(-l)); };
        reference.setProbHit(probability(hit));
        reference.setProbMiss(probability(miss));
        reference.setClampingThresMin(1e-6);
        reference.setClampingThresMax(1.0 - 1e-6);

        const auto start = Clock::now();
        VoxelKeySet free_cells, hit_cells;
        free_cells.reserve(points.size());
        hit_cells.reserve(points.size());
        for (const auto& p : points) {
            rays.castRay(origin, p, free_cells, hit_cells);
        }
        const auto custom_rays_done = Clock::now();

        for (const auto& key : hit_cells) {
            free_cells.erase(key);
        }
        const auto custom_prepare_done = Clock::now();

        custom.updateLogLikelihood(free_cells, hit_cells, miss, hit);
        const auto custom_done = Clock::now();

        // Same stages as insertPointCloud(..., lazy_eval=false, discretize=false).
        const auto reference_start = Clock::now();
        octomap::KeySet reference_free, reference_hits;
        reference.computeUpdate(
            reference_points,
            octomap::point3d(origin.x(), origin.y(), origin.z()),
            reference_free, reference_hits, range);
        const auto reference_prepare_done = Clock::now();

        for (const auto& key : reference_free) {
            reference.updateNode(key, false, false);
        }
        for (const auto& key : reference_hits) {
            reference.updateNode(key, true, false);
        }
        const auto reference_done = Clock::now();

        auto ms = [](auto begin, auto end) {
            return std::chrono::duration<double, std::milli>(end - begin).count();
        };
        std::cout << "raw_points,finite_points,inserted_points,excluded_finite_points,pose_delta_ms,custom_ms,octomap_ms\n"
                  << static_cast<std::size_t>(cloud->width) * cloud->height << ','
                  << sensor_points.size() << ',' << points.size() << ','
                  << sensor_points.size() - points.size() << ',' << pose_delta * 1000 << ','
                  << ms(start, custom_done) << ','
                  << ms(reference_start, reference_done) << '\n';
        std::cout
            << "Stage,Custom(ms),OctoMap(ms)\n"
            << "Ray traversal + deduplication + conflict removal,"
            << ms(start, custom_prepare_done) << ','
            << ms(reference_start, reference_prepare_done) << '\n'
            << "Tree insertion + ancestor updates,"
            << ms(custom_prepare_done, custom_done) << ','
            << ms(reference_prepare_done, reference_done) << '\n'
            << "Total," << ms(start, custom_done) << ','
            << ms(reference_start, reference_done) << '\n';
        std::cout
            << "Custom ray traversal + set insertion: "
            << ms(start, custom_rays_done) << " ms\n"
            << "Custom conflict removal: "
            << ms(custom_rays_done, custom_prepare_done) << " ms\n";
        std::cout << "Insertion includes ray traversal, deduplication and tree updates. "
                     "Capture, conversion, transforms and visualization are excluded.\n"
                     "Timing comparison only; existing custom profiler overhead and tree/pruning differences remain.\n";
    } catch (const std::exception& e) {
        std::cerr << "Benchmark failed: " << e.what() << '\n';
        result = 1;
    }
    rclcpp::shutdown();
    return result;
}
