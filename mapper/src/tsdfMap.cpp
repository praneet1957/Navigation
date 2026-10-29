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
    update(voxel_map);
    profiler_->stop("updateTSDFMap");

}

void tsdfMap::transformPointCloud(const std::vector<Point3D>& point_cloud, const Transformation& world_T_sensor, std::vector<Point3D>& transformed_points){
    transformed_points.clear();
    transformed_points.reserve(point_cloud.size());

    const Eigen::Matrix3f rotation = world_T_sensor.block<3, 3>(0, 0);
    const Point3D translation = world_T_sensor.block<3, 1>(0, 3);

    for (const auto& point : point_cloud) {
        transformed_points.push_back(static_cast<Point3D>((rotation * point + translation)));
    }

}

void tsdfMap::mergePointCloud(const std::vector<Point3D>& point_cloud,std::vector<Point3D>& merged_point_cloud ){
    std::unordered_map<VoxelKey, Point3D, VoxelKeyHash> avg_pt_cloud;
    std::unordered_map<VoxelKey, int, VoxelKeyHash> num_visits;

    for (const auto& point : point_cloud){
        VoxelKey vox_key;
        vox_key.worldToVoxelKey(point, resolution_);
        if (avg_pt_cloud.find(vox_key) == avg_pt_cloud.end()){
            avg_pt_cloud[vox_key] = point;
            num_visits[vox_key]   = 1;
        } else {
            avg_pt_cloud[vox_key] = (avg_pt_cloud[vox_key] * num_visits[vox_key] + point)/( num_visits[vox_key] + 1);
            num_visits[vox_key]   += 1;
        }
    }

    // convert to vector
    merged_point_cloud.clear();
    for(const auto& [vox, pt] : avg_pt_cloud){
        merged_point_cloud.push_back(pt);
    }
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
