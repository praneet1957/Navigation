#include "octreeVisualizer.h"

#include <cstddef>

OctreeVisualizer::OctreeVisualizer(
    rclcpp::Node& node, const std::string& topic)
    : resolution_(Parameter::getInstance()->getResolution()) {
    const auto params = Parameter::getInstance();
    const std::string prefix =
        topic.empty() ? params->getOctreeTopic() : topic;
    const auto qos = rclcpp::QoS(static_cast<std::size_t>(
        params->getVisualizerHistoryDepth())).transient_local();

    occupied_publisher_ =
        node.create_publisher<visualization_msgs::msg::Marker>(
            prefix + "/occupied", qos);
    free_publisher_ =
        node.create_publisher<visualization_msgs::msg::Marker>(
            prefix + "/free_unknown", qos);

    for (auto* marker : {&occupied_marker_, &free_marker_}) {
        marker->id = 0;
        marker->type = visualization_msgs::msg::Marker::CUBE_LIST;
        marker->pose.orientation.w = 1.0;
        marker->scale.x = resolution_;
        marker->scale.y = resolution_;
        marker->scale.z = resolution_;
        marker->color.a = 1.0f;
    }

    occupied_marker_.ns = "octree_occupied";
    occupied_marker_.color.r = 0.92f;
    occupied_marker_.color.g = 0.28f;
    occupied_marker_.color.b = 0.16f;

    free_marker_.ns = "octree_free_unknown";
    free_marker_.color.r = 0.12f;
    free_marker_.color.g = 0.62f;
    free_marker_.color.b = 0.78f;
}

std::size_t OctreeVisualizer::publish(
    const Octree& octree, const std_msgs::msg::Header& header) {
    octree.getLeaves(leaves_);
    return publish(leaves_, header);
}

std::size_t OctreeVisualizer::publish(
    const std::vector<OctreeLeaf>& leaves, const std_msgs::msg::Header& header) {

    occupied_marker_.points.clear();
    free_marker_.points.clear();

    for (const auto& leaf : leaves) {
        auto& marker = leaf.log_odds > 0.0f
            ? occupied_marker_ : free_marker_;

        Point3D center;
        leaf.key.keyToCenter(center, resolution_);

        marker.points.emplace_back();
        auto& point = marker.points.back();
        point.x = center.x();
        point.y = center.y();
        point.z = center.z();
    }

    for (auto* marker : {&occupied_marker_, &free_marker_}) {
        marker->header = header;
        marker->action = marker->points.empty()
            ? visualization_msgs::msg::Marker::DELETE
            : visualization_msgs::msg::Marker::ADD;
    }

    occupied_publisher_->publish(occupied_marker_);
    free_publisher_->publish(free_marker_);
    return leaves.size();
}
