#include "occupancyMap.h"
#if BUILD_VISUALIZER
#include "visualizer.h"
#endif

std::shared_ptr<Mapper> Mapper::mapper_ = nullptr;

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


void OccupancyMap::transformPointCloud(const std::vector<Point3D>& point_cloud, const Transformation& world_T_sensor, std::vector<Point3D>& transformed_points) {
    transformed_points.clear();
    transformed_points.reserve(point_cloud.size());

    const Eigen::Matrix3f rotation = world_T_sensor.block<3, 3>(0, 0);
    const Point3D translation = world_T_sensor.block<3, 1>(0, 3);

    for (const auto& point : point_cloud) {
        transformed_points.push_back(static_cast<Point3D>((rotation * point + translation)));
    }
}


void OccupancyMap::mergePointCloud(const std::vector<Point3D>& point_cloud,std::vector<Point3D>& merged_point_cloud ){
    std::unordered_map<VoxelKey, Point3D, VoxelKeyHash> avg_pt_cloud;
    std::unordered_map<VoxelKey, int, VoxelKeyHash> num_visits;

    for (const auto& point : point_cloud){
        VoxelKey vox_key;
        vox_key.worldToVoxelKey(point, resolution_);
        if (avg_pt_cloud.find(vox_key) == avg_pt_cloud.end()){
            avg_pt_cloud[vox_key] = point;
            num_visits[vox_key] = 1;
        } else {
            avg_pt_cloud[vox_key] = (avg_pt_cloud[vox_key] * num_visits[vox_key] + point)/( num_visits[vox_key] + 1);
            num_visits[vox_key] += 1;
        }
    }

    // convert to vector
    merged_point_cloud.clear();
    for(const auto& [vox, pt] : avg_pt_cloud){
        merged_point_cloud.push_back(pt);
    }
}
