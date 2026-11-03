#include "tsdfMap.h"
#if BUILD_VISUALIZER
#include "visualizer.h"
#endif

std::shared_ptr<tsdfMap> tsdfMap::tsdf_map_ = nullptr;

tsdfMap::tsdfMap(){
    params_ = Parameter::getInstance();
    truncation_distance_ = params_->getTruncationDistance();
    resolution_ = params_->getResolution();
}

void tsdfMap::processPointCloud(const std::vector<Point3D>& point_cloud, const Transformation& world_T_sensor){
    std::unordered_map<std::string, TsdfVoxelKeySet> voxel_map;
    voxel_map["tsdf"];
    const Point3D sensor_origin = world_T_sensor.block<3, 1>(0, 3);
    std::vector<Point3D> world_points;
    transformPointCloud(point_cloud, world_T_sensor, world_points);

    profiler_->start("castRay");
    for (const auto& point : world_points) {
        cast_ray_.castRay(sensor_origin, point, voxel_map);
    }
    profiler_->stop("castRay");

    profiler_->start("updateTSDFMap");
    std::unordered_map<VoxelKey, tsdfVoxel, VoxelKeyHash> updated_voxels;
    update(voxel_map, updated_voxels);
    profiler_->stop("updateTSDFMap");

}


void tsdfMap::update(std::unordered_map<std::string, TsdfVoxelKeySet>& voxel_map, std::unordered_map<VoxelKey, tsdfVoxel, VoxelKeyHash>& updated_tsdf_voxel_map ){
    // Lets assume linear tape off for now;
    updated_tsdf_voxel_map.clear();

    for(auto& voxel : voxel_map["tsdf"]){
        float sdf = voxel.getDistance();
        if (sdf < - truncation_distance_){
            continue;
        }
        const VoxelKey& key = voxel;
        auto it = voxels.find(key);

        const float weight = params_->getTsdfMeasurementWeight(); 

        if (it == voxels.end()){
            voxels[key] = tsdfVoxel(key, weight, sdf);
        } else {
            it->second.updateVoxel(sdf, weight);
        }
        updated_tsdf_voxel_map[key] = voxels.at(key);
    }
#if BUILD_VISUALIZER
    // Persistent distances are in metres; publish the complete observed map.
    std::vector<TsdfMarkerVoxel> snapshot;
    snapshot.reserve(voxels.size());
    for (const auto& [key, voxel] : voxels) {
        Point3D center;
        key.keyToCenter(center, resolution_);
        snapshot.push_back({center, voxel.getDistance(), voxel.getWeight()});
    }
    Visualizer::getInstance().publishPendingTsdf(snapshot);
#endif
}
