#include "visualizer.h"
#include "comm.h"
#include "parameters.h"
#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>

Visualizer& Visualizer::getInstance() {
    static Visualizer instance;
    return instance;
}

Visualizer::Visualizer() : node_(Comm::getInstance()) {
    const auto params = Parameter::getInstance();
    resolution_ = params->getResolution();
    publish_period_ = std::chrono::milliseconds(params->getVisualizerPeriodMs());
    truncation_ = params->getTruncationDistance();
    const auto qos = rclcpp::QoS(params->getVisualizerHistoryDepth()).transient_local();
    const auto prefix = params->getOctreeTopic();
    occupied_ = node_->create_publisher<Marker>(prefix + "/occupied", qos);
    free_ = node_->create_publisher<Marker>(prefix + "/free_unknown", qos);
    surface_ = node_->create_publisher<Marker>(prefix + "/elevation", qos);
    tsdf_ = node_->create_publisher<Marker>(prefix + "/tsdf", qos);
    esdf_ = node_->create_publisher<Marker>(prefix + "/esdf", qos);
    global_path_ = node_->create_publisher<nav_msgs::msg::Path>(prefix + "/global_path", qos);
    esdf_surface_ = node_->create_publisher<Marker>(prefix + "/elevation_esdf", qos);
    esdf_max_distance_ = params->getEsdfMaxDistance();
}

Visualizer::Marker Visualizer::makeMarker(
    const std_msgs::msg::Header& header, const char* ns) const {
    if (header.frame_id.empty()) throw std::invalid_argument("Marker frame_id must not be empty");
    Marker marker;
    marker.header = header;
    marker.ns = ns;
    marker.id = 0;
    marker.type = Marker::CUBE_LIST;
    marker.pose.orientation.w = 1.0;
    marker.scale.x = marker.scale.y = marker.scale.z = resolution_;
    marker.color.a = 1.0f;
    return marker;
}

void Visualizer::append(Marker& marker, const Point3D& center) {
    if (!center.allFinite()) return;
    geometry_msgs::msg::Point point;
    point.x = center.x(); point.y = center.y(); point.z = center.z();
    marker.points.push_back(point);
}

void Visualizer::publish(rclcpp::Publisher<Marker>& publisher, Marker& marker) {
    marker.action = marker.points.empty() ? Marker::DELETE : Marker::ADD;
    publisher.publish(marker);
}

std::size_t Visualizer::publishOccupancy(
    const std::vector<OccupancyMarkerVoxel>& voxels, const std_msgs::msg::Header& header) {
    auto occupied = makeMarker(header, "octree_occupied");
    auto free = makeMarker(header, "octree_free_unknown");
    occupied.color.r = 0.92f; occupied.color.g = 0.28f; occupied.color.b = 0.16f;
    free.color.r = 0.12f; free.color.g = 0.62f; free.color.b = 0.78f;
    for (const auto& voxel : voxels) append(voxel.occupied ? occupied : free, voxel.center);
    publish(*occupied_, occupied); publish(*free_, free);
    return occupied.points.size() + free.points.size();
}

std::size_t Visualizer::publishTsdf(
    const std::vector<TsdfMarkerVoxel>& voxels, const std_msgs::msg::Header& header) {
    auto marker = makeMarker(header, "tsdf_surface_band");
    marker.color.r = 0.3f; marker.color.g = 0.6f; marker.color.b = 1.0f;
    for (const auto& voxel : voxels) {
        if (std::isfinite(voxel.weight) && voxel.weight > 0.0f &&
            std::isfinite(voxel.sdf) && std::abs(voxel.sdf) < truncation_) {
            append(marker, voxel.center);
        }
    }
    publish(*tsdf_, marker);
    return marker.points.size();
}

std::size_t Visualizer::publishSurface(
    const std::vector<Point3D>& points, const std_msgs::msg::Header& header) {
    auto marker = makeMarker(header, "elevation_surface");
    marker.scale.z = 0.02;
    marker.color.r = 0.2f; marker.color.g = 0.85f; marker.color.b = 0.3f;

    // Colour range spans the heights in this snapshot.
    float z_min = std::numeric_limits<float>::max();
    float z_max = std::numeric_limits<float>::lowest();
    for (const auto& point : points) {
        if (!point.allFinite()) continue;
        z_min = std::min(z_min, point.z());
        z_max = std::max(z_max, point.z());
    }
    const float z_span = std::max(z_max - z_min, 1e-3f);

    marker.points.reserve(points.size());
    marker.colors.reserve(points.size());
    for (const auto& point : points) {
        if (!point.allFinite()) continue; // Keep points and colors aligned.
        append(marker, point);
        // Blue (low) -> cyan -> green -> yellow -> red (high).
        const float t = std::clamp((point.z() - z_min) / z_span, 0.0f, 1.0f);
        std_msgs::msg::ColorRGBA color;
        color.a = 1.0f;
        color.r = std::clamp(4.0f * t - 2.0f, 0.0f, 1.0f);
        color.g = std::clamp(t < 0.5f ? 4.0f * t : 4.0f - 4.0f * t, 0.0f, 1.0f);
        color.b = std::clamp(2.0f - 4.0f * t, 0.0f, 1.0f);
        marker.colors.push_back(color);
    }
    publish(*surface_, marker);
    return marker.points.size();
}

std::size_t Visualizer::publishPath(
    const std::vector<Point3D>& path, const std_msgs::msg::Header& header) {
    if (header.frame_id.empty()) throw std::invalid_argument("Path frame_id must not be empty");
    nav_msgs::msg::Path msg;
    msg.header = header;
    msg.poses.reserve(path.size());
    for (const auto& point : path) {
        if (!point.allFinite()) continue;
        geometry_msgs::msg::PoseStamped pose;
        pose.header = header;
        pose.pose.position.x = point.x();
        pose.pose.position.y = point.y();
        pose.pose.position.z = point.z();
        pose.pose.orientation.w = 1.0;
        msg.poses.push_back(pose);
    }
    // Face each pose along the path so RViz pose arrows are meaningful.
    for (std::size_t i = 0; i + 1 < msg.poses.size(); ++i) {
        const auto& a = msg.poses[i].pose.position;
        const auto& b = msg.poses[i + 1].pose.position;
        const double yaw = std::atan2(b.y - a.y, b.x - a.x);
        msg.poses[i].pose.orientation.z = std::sin(yaw / 2.0);
        msg.poses[i].pose.orientation.w = std::cos(yaw / 2.0);
    }
    if (msg.poses.size() >= 2) {
        msg.poses.back().pose.orientation = msg.poses[msg.poses.size() - 2].pose.orientation;
    }
    global_path_->publish(msg);
    return msg.poses.size();
}

std::size_t Visualizer::publishPath(const std::vector<Point3D>& path) {
    std_msgs::msg::Header header;
    {
        std::lock_guard<std::mutex> lock(occupancy_mutex_);
        header = mapping_header_;
    }
    if (header.frame_id.empty()) return 0;
    return publishPath(path, header);
}

void Visualizer::setMappingHeader(const std_msgs::msg::Header& header) {
    std::lock_guard<std::mutex> lock(occupancy_mutex_);
    if (mapping_header_.frame_id != header.frame_id) occupancy_voxels_.clear();
    mapping_header_ = header;
}

void Visualizer::publishPendingTsdf(const std::vector<TsdfMarkerVoxel>& voxels) {
    std::lock_guard<std::mutex> lock(occupancy_mutex_);
    const auto now = std::chrono::steady_clock::now();
    if (mapping_header_.frame_id.empty() || now - last_tsdf_publish_ < publish_period_) return;
    [[maybe_unused]] const auto count = publishTsdf(voxels, mapping_header_);
    // RCLCPP_INFO_THROTTLE(node_->get_logger(), *node_->get_clock(), 5000,
    //     "TSDF markers: %zu of %zu voxels within |sdf| < %.3f m, frame '%s'",
    //     count, voxels.size(), truncation_, mapping_header_.frame_id.c_str());
    last_tsdf_publish_ = now;
}

void Visualizer::updateOccupancyVoxel(const std::array<int, 3>& key,
                                     const Point3D& center, bool occupied) {
    std::lock_guard<std::mutex> lock(occupancy_mutex_);
    // Standalone octree users can opt in by supplying a frame first.
    if (mapping_header_.frame_id.empty()) return;
    occupancy_voxels_.insert_or_assign(key, OccupancyMarkerVoxel{center, occupied});
}

void Visualizer::publishPendingOccupancy(const std::vector<Point3D>& surface) {
    std::lock_guard<std::mutex> lock(occupancy_mutex_);
    const auto now = std::chrono::steady_clock::now();
    if (mapping_header_.frame_id.empty() || now - last_publish_ < publish_period_) return;
    std::vector<OccupancyMarkerVoxel> snapshot;
    snapshot.reserve(occupancy_voxels_.size());
    for (const auto& entry : occupancy_voxels_) snapshot.push_back(entry.second);
    publishOccupancy(snapshot, mapping_header_);
    publishSurface(surface, mapping_header_);
    last_publish_ = now;
}

std::size_t Visualizer::publishEsdf(
    const std::vector<EsdfMarkerVoxel>& voxels, const std_msgs::msg::Header& header) {
    auto marker = makeMarker(header, "esdf_distance_field");
    for (const auto& voxel : voxels) {
        if (!voxel.observed || !voxel.center.allFinite() || !std::isfinite(voxel.distance) ||
            std::abs(voxel.distance) > truncation_) continue;
        append(marker, voxel.center);
        std_msgs::msg::ColorRGBA color;
        color.a = 1.0f;
        // Red inside, green at zero, blue outside; scaled to the visible band.
        const float magnitude = std::min(std::abs(voxel.distance) / truncation_, 1.0f);
        color.g = 1.0f - magnitude;
        if (voxel.distance < 0) color.r = magnitude;
        else color.b = magnitude;
        marker.colors.push_back(color);
    }
    publish(*esdf_, marker);
    return marker.points.size();
}

void Visualizer::publishPendingEsdf(const std::vector<EsdfMarkerVoxel>& voxels) {
    std::lock_guard<std::mutex> lock(occupancy_mutex_);
    const auto now = std::chrono::steady_clock::now();
    if (mapping_header_.frame_id.empty() || now - last_esdf_publish_ < publish_period_) return;
    [[maybe_unused]] const auto count = publishEsdf(voxels, mapping_header_);
    // RCLCPP_INFO_THROTTLE(node_->get_logger(), *node_->get_clock(), 5000,
    //     "ESDF markers: %zu voxels within |distance| <= %.3f m, frame '%s'",
    //     count, truncation_, mapping_header_.frame_id.c_str());
    last_esdf_publish_ = now;
}

std::size_t Visualizer::publishEsdfSurface(
    const std::vector<EsdfMarkerVoxel>& cells, const std_msgs::msg::Header& header) {
    auto marker = makeMarker(header, "elevation_esdf");
    marker.scale.z = 0.02;
    marker.points.reserve(cells.size());
    marker.colors.reserve(cells.size());
    for (const auto& cell : cells) {
        if (!cell.center.allFinite()) continue; // Keep points and colors aligned.
        append(marker, cell.center);
        std_msgs::msg::ColorRGBA color;
        color.a = 1.0f;
        if (!cell.observed || !std::isfinite(cell.distance) || cell.distance > esdf_max_distance_) {
            // No ESDF voxel above this cell: grey.
            color.r = color.g = color.b = 0.5f;
        } else {
            // Red (at or inside an obstacle) -> yellow -> green -> cyan -> blue (d_max or more).
            const float t = std::clamp(cell.distance / esdf_max_distance_, 0.0f, 1.0f);
            color.r = std::clamp(2.0f - 4.0f * t, 0.0f, 1.0f);
            color.g = std::clamp(t < 0.5f ? 4.0f * t : 4.0f - 4.0f * t, 0.0f, 1.0f);
            color.b = std::clamp(4.0f * t - 2.0f, 0.0f, 1.0f);
        }
        marker.colors.push_back(color);
    }
    publish(*esdf_surface_, marker);
    return marker.points.size();
}

void Visualizer::publishPendingEsdfSurface(const std::vector<EsdfMarkerVoxel>& cells) {
    std::lock_guard<std::mutex> lock(occupancy_mutex_);
    const auto now = std::chrono::steady_clock::now();
    if (mapping_header_.frame_id.empty() || now - last_esdf_surface_publish_ < publish_period_) return;
    publishEsdfSurface(cells, mapping_header_);
    last_esdf_surface_publish_ = now;
}

void Visualizer::publishPendingSurface(const std::vector<Point3D>& surface) {
    std::lock_guard<std::mutex> lock(occupancy_mutex_);
    const auto now = std::chrono::steady_clock::now();
    if (mapping_header_.frame_id.empty() || now - last_surface_publish_ < publish_period_) return;
    [[maybe_unused]] const auto count = publishSurface(surface, mapping_header_);
    // RCLCPP_INFO_THROTTLE(node_->get_logger(), *node_->get_clock(), 5000,
    //     "Surface markers: %zu columns, frame '%s'",
    //     count, mapping_header_.frame_id.c_str());
    last_surface_publish_ = now;
}
