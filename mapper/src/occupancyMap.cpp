#include "occupancyMap.h"

std::shared_ptr<OccupancyMap> OccupancyMap::occupancy_map_ = nullptr;

OccupancyMap::OccupancyMap() {
    params_   = Parameter::getInstance();
    log_odds_free_ = params_->getLogOddsFree();
    log_odds_occupied_ = params_->getLogOddsOccupied();
    robot_height_ = params_->getRobotHeight();
}

void OccupancyMap::processPointCloud(const std::vector<Point3D>& point_cloud, const Transformation& world_T_sensor) {
    VoxelKeySet unoccupied_voxels;
    VoxelKeySet occupied_voxels;
    std::vector<Point3D> transformed_points;
    std::unordered_map<std::pair<VoxelIndex,VoxelIndex> , float, XYHash> elevation_points;

    Point3D sensor_origin = world_T_sensor.block<3, 1>(0, 3); 
    profiler_->start("transformPointCloud");
    transformPointCloud(point_cloud, world_T_sensor, transformed_points);
    profiler_->stop("transformPointCloud");

    unoccupied_voxels.reserve(transformed_points.size());
    occupied_voxels.reserve(transformed_points.size());

    profiler_->start("castRay");
    for (const auto& point : transformed_points) {
        cast_ray_.castRay(sensor_origin, point,
                          unoccupied_voxels, occupied_voxels);
        for (const auto& occupied_voxel : occupied_voxels) {
            const auto voxel2D = std::make_pair(
                occupied_voxel.getX(), occupied_voxel.getY());
            
            if (elevation_points.find(voxel2D) != elevation_points.end()){
                if (elevation_points[voxel2D] < point.z() && point.z() < robot_height_) elevation_points[voxel2D] = point.z();
            } else {
                if (point.z() < robot_height_)
                    elevation_points[voxel2D] = point.z();
                else 
                    elevation_points[voxel2D] = point.z();
            }
        }
    }
    profiler_->stop("castRay");

    // Occupied endpoints take precedence within this scan.
    for (const auto& key : occupied_voxels) {
        unoccupied_voxels.erase(key);
    }

    profiler_->start("updateLogLikelihood");
    bool updated = octree_.updateLogLikelihood(unoccupied_voxels, occupied_voxels, log_odds_free_, log_odds_occupied_);
    profiler_->stop("updateLogLikelihood");

    profiler_->start("updateElevationMap");
    elevation_map_.update_elevation_map(elevation_points);
    profiler_->stop("updateElevationMap");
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
