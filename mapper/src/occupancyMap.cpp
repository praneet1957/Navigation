#include "occupancyMap.h"
#if BUILD_VISUALIZER
#include "visualizer.h"
#endif


OccupancyMap::OccupancyMap() {
    params_   = Parameter::getInstance();
    log_odds_free_ = params_->getLogOddsFree();
    log_odds_occupied_ = params_->getLogOddsOccupied();
    robot_height_ = params_->getRobotHeight();
    resolution_ = params_->getResolution();
}

void OccupancyMap::processPointCloud(const std::vector<Point3D>& point_cloud, const Transformation& world_T_sensor) {
    std::unordered_map<std::string, VoxelKeySet> voxel_map;
    auto& unoccupied_voxels = voxel_map["unoccupied"];
    auto& occupied_voxels = voxel_map["occupied"];
    std::vector<Point3D> transformed_points;
    std::vector<Point3D> merged_points;
    std::unordered_map<std::pair<VoxelIndex,VoxelIndex> , float, XYHash> elevation_points;

    Point3D sensor_origin = world_T_sensor.block<3, 1>(0, 3); 
    profiler_->start("transformPointCloud");
    transformPointCloud(point_cloud, world_T_sensor, transformed_points);
    profiler_->stop("transformPointCloud");

    unoccupied_voxels.reserve(transformed_points.size());
    occupied_voxels.reserve(transformed_points.size());

    profiler_->start("mergePointCloud");
    mergePointCloud(transformed_points, merged_points);
    profiler_->stop("mergePointCloud");

    profiler_->start("castRay");
    for (const auto& point : merged_points) {
        cast_ray_.castRay(sensor_origin, point, voxel_map);
    }
    profiler_->stop("castRay");

    // Occupied endpoints take precedence within this scan.
    for (const auto& key : occupied_voxels) {
        unoccupied_voxels.erase(key);
    }

    profiler_->start("updateLogLikelihood");
    bool updated = octree_.updateLogLikelihood(unoccupied_voxels, occupied_voxels, log_odds_free_, log_odds_occupied_);
    profiler_->stop("updateLogLikelihood");

    // Aggregate once per scan using each occupied voxel's own height.
    for (const auto& occupied_voxel : occupied_voxels) {
        Point3D center;
        occupied_voxel.keyToCenter(center, params_->getResolution());
        if (center.z() >= robot_height_) {
            continue;
        }
        const auto voxel2D = std::make_pair(
            occupied_voxel.getX(), occupied_voxel.getY());
        auto [it, inserted] = elevation_points.try_emplace(voxel2D, center.z());
        if (!inserted && center.z() > it->second) {
            it->second = center.z();
        }
    }

    profiler_->start("updateElevationMap");
    elevation_map_.update_elevation_map(elevation_points);
    profiler_->stop("updateElevationMap");
#if BUILD_VISUALIZER
    std::vector<Point3D> surface;
    elevation_map_.getSurfacePoints(surface);
    Visualizer::getInstance().publishPendingOccupancy(surface);
#endif
}

