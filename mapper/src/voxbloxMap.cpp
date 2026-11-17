#include "voxbloxMap.h"

voxbloxMap::voxbloxMap(){
    params_ = Parameter::getInstance();
    truncation_distance_ = params_->getTruncationDistance();
    resolution_ = params_->getResolution();
    tsdf_map_ = tsdfMap::getInstance();
    esdf_map_ = esdfMap::getInstance();
}

void voxbloxMap::processPointCloud(const std::vector<Point3D>& point_cloud, const Transformation& world_T_sensor){
    std::unordered_map<std::string, TsdfVoxelMap> voxel_map;
    std::unordered_map<VoxelKey, tsdfVoxel, VoxelKeyHash> updated_tsdf_voxel_map;
    
    voxel_map["tsdf"];
    std::vector<Point3D> transformed_points;
    std::vector<Point3D> merged_points;

    Point3D sensor_origin = world_T_sensor.block<3, 1>(0, 3); 
    profiler_->start("transformPointCloud");
    transformPointCloud(point_cloud, world_T_sensor, transformed_points);
    profiler_->stop("transformPointCloud");

    profiler_->start("mergePointCloud");
    mergePointCloud(transformed_points, merged_points);
    profiler_->stop("mergePointCloud");

    profiler_->start("castRay");
    for (const auto& point : merged_points) {
        cast_ray_.castRay(sensor_origin, point, voxel_map);
    }
    profiler_->stop("castRay");

    profiler_->start("updateTSDFMap");
    tsdf_map_->update(voxel_map, updated_tsdf_voxel_map);
    profiler_->stop("updateTSDFMap");

    // Recompute surface heights only for the (x, y) columns touched this scan.
    profiler_->start("updateTSDFSurfaceMap");
    tsdf_map_->getSurface(updated_tsdf_voxel_map, updated_tsdf_surface_map_);
    profiler_->stop("updateTSDFSurfaceMap");

    profiler_->start("updateESDFMap");
    std::cout << "Updating ESDF map with " << updated_tsdf_voxel_map.size() << " voxels." << std::endl;
    esdf_map_->update(updated_tsdf_voxel_map);
    std::cout << "ESDF map updated." << std::endl;
    profiler_->stop("updateESDFMap");

    profiler_->start("updateESDFSurfaceMap");
    esdf_map_->getSurface(updated_tsdf_surface_map_, updated_esdf_surface_map_);
    profiler_->stop("updateESDFSurfaceMap");

}


