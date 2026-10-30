#include "tsdfMap.h"
#if BUILD_VISUALIZER
#include "visualizer.h"
#endif

tsdfMap::tsdfMap(){
    params_ = Parameter::getInstance();

    truncation_distance_ = params_->getTruncationDistance();
    resolution_ = params_->getResolution();
}

void tsdfMap::processPointCloud(const std::vector<Point3D>& point_cloud, const Transformation& world_T_sensor){
    std::unordered_map<std::string, TsdfVoxelKeySet> voxel_map;
    voxel_map["tsdf"];

    profiler_->start("castRay");
    for (const auto& point : point_cloud) {
        cast_ray_.castRay(sensor_origin, point, voxel_map);
    }
    profiler_->stop("castRay");

    profiler_->start("updateTSDFMap");
    update(voxel_map);
    profiler_->stop("updateTSDFMap");

}


void tsdfMap::update(std::unordered_map<std::string, TsdfVoxelKeySet>& voxel_map ){
    // Lets assume linear tape off for now;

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
