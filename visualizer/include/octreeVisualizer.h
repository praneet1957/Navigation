#ifndef OCTREE_VISUALIZER_H
#define OCTREE_VISUALIZER_H

#include <cstddef>
#include <memory>
#include <string>
#include <vector>

#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/header.hpp>
#include <visualization_msgs/msg/marker.hpp>

#include "octree.h"

class OctreeVisualizer {
public:
    explicit OctreeVisualizer(rclcpp::Node& node,
                              const std::string& topic = {});

    std::size_t publish(const Octree& octree,
                        const std_msgs::msg::Header& header);

    // Publish an immutable snapshot without accessing the live octree.
    std::size_t publish(const std::vector<OctreeLeaf>& leaves,
                        const std_msgs::msg::Header& header);

    std::size_t publishElevation(const std::vector<Point3D>& points,
                                 const std_msgs::msg::Header& header);

private:
    float resolution_;
    rclcpp::Publisher<visualization_msgs::msg::Marker>::SharedPtr elevation_publisher_;
    visualization_msgs::msg::Marker elevation_marker_;
    rclcpp::Publisher<visualization_msgs::msg::Marker>::SharedPtr occupied_publisher_;
    rclcpp::Publisher<visualization_msgs::msg::Marker>::SharedPtr free_publisher_;
    std::vector<OctreeLeaf> leaves_;
    visualization_msgs::msg::Marker occupied_marker_;
    visualization_msgs::msg::Marker free_marker_;
};

#endif