#ifndef MAPPING_VISUALIZER_H
#define MAPPING_VISUALIZER_H

#include <memory>
#include <map>
#include <array>
#include <mutex>
#include <chrono>
#include <vector>
#include <std_msgs/msg/header.hpp>
#include <visualization_msgs/msg/marker.hpp>
#include <nav_msgs/msg/path.hpp>
#include <rclcpp/rclcpp.hpp>
#include "utilities.h"

// Immutable snapshots: callers synchronize access to their map before copying.
struct OccupancyMarkerVoxel {
    Point3D center;
    bool occupied;
};
struct TsdfMarkerVoxel {
    Point3D center;
    float sdf; // Metres, not a normalized TSDF.
    float weight;
};

struct EsdfMarkerVoxel {
    Point3D center;
    float distance; // Signed metres.
    bool observed;
};

class Visualizer {
public:
    static Visualizer& getInstance();
    Visualizer(const Visualizer&) = delete;
    Visualizer& operator=(const Visualizer&) = delete;

    void setMappingHeader(const std_msgs::msg::Header& header);
    void updateOccupancyVoxel(const std::array<int, 3>& key, const Point3D& center, bool occupied);
    // Flush accumulated leaf changes on the mapping thread at the configured interval.
    void publishPendingOccupancy(const std::vector<Point3D>& surface);
    void publishPendingEsdf(const std::vector<EsdfMarkerVoxel>& voxels);
    void publishPendingTsdf(const std::vector<TsdfMarkerVoxel>& voxels);
    // 2.5D surface points (cell centre x, y; surface height z), throttled independently.
    void publishPendingSurface(const std::vector<Point3D>& surface);
    // Elevation surface coloured by ESDF clearance (center.z = surface height), throttled.
    void publishPendingEsdfSurface(const std::vector<EsdfMarkerVoxel>& cells);
    std::size_t publishEsdfSurface(const std::vector<EsdfMarkerVoxel>& cells,
                                  const std_msgs::msg::Header& header);

    std::size_t publishOccupancy(const std::vector<OccupancyMarkerVoxel>& voxels,
                                const std_msgs::msg::Header& header);
    std::size_t publishTsdf(const std::vector<TsdfMarkerVoxel>& voxels,
                           const std_msgs::msg::Header& header);
    std::size_t publishEsdf(const std::vector<EsdfMarkerVoxel>& voxels,
                           const std_msgs::msg::Header& header);
    std::size_t publishSurface(const std::vector<Point3D>& points,
                              const std_msgs::msg::Header& header);
    // Global path as world points, published unthrottled; an empty path clears RViz.
    std::size_t publishPath(const std::vector<Point3D>& path,
                           const std_msgs::msg::Header& header);
    // Same, using the mapping header; skipped until setMappingHeader has run.
    std::size_t publishPath(const std::vector<Point3D>& path);
private:
    Visualizer();
    using Marker = visualization_msgs::msg::Marker;
    Marker makeMarker(const std_msgs::msg::Header& header, const char* ns) const;
    static void append(Marker& marker, const Point3D& center);
    static void publish(rclcpp::Publisher<Marker>& publisher, Marker& marker);
    // Retain the node for the lifetime of its publishers.
    std::shared_ptr<rclcpp::Node> node_;
    rclcpp::Publisher<Marker>::SharedPtr occupied_, free_, tsdf_, esdf_, surface_, esdf_surface_;
    float esdf_max_distance_ = 2.0f;
    std::chrono::steady_clock::time_point last_esdf_surface_publish_{};
    rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr global_path_;
    float resolution_, truncation_;
    std::mutex occupancy_mutex_;
    std::map<std::array<int, 3>, OccupancyMarkerVoxel> occupancy_voxels_;
    std_msgs::msg::Header mapping_header_;
    std::chrono::steady_clock::time_point last_publish_{};
    std::chrono::steady_clock::time_point last_tsdf_publish_{};
    std::chrono::steady_clock::time_point last_esdf_publish_{};
    std::chrono::steady_clock::time_point last_surface_publish_{};
    std::chrono::milliseconds publish_period_{2000};
};
#endif
