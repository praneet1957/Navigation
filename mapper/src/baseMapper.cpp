#include "baseMapper.h"

std::shared_ptr<Mapper> Mapper::mapper_ = nullptr;

Mapper::Mapper(){
    params_ = Parameter::getInstance();
}

void Mapper::transformPointCloud(const std::vector<Point3D>& point_cloud, const Transformation& world_T_sensor, std::vector<Point3D>& transformed_points){
    transformed_points.clear();
    transformed_points.reserve(point_cloud.size());

    const Eigen::Matrix3f rotation = world_T_sensor.block<3, 3>(0, 0);
    const Point3D translation = world_T_sensor.block<3, 1>(0, 3);

    for (const auto& point : point_cloud) {
        transformed_points.push_back(static_cast<Point3D>((rotation * point + translation)));
    }

}

void Mapper::mergePointCloud(const std::vector<Point3D>& point_cloud,std::vector<Point3D>& merged_point_cloud ){
    std::unordered_map<VoxelKey, Point3D, VoxelKeyHash> avg_pt_cloud;
    std::unordered_map<VoxelKey, int, VoxelKeyHash> num_visits;
    float resolution = params_->getResolution();

    for (const auto& point : point_cloud){
        VoxelKey vox_key;
        vox_key.worldToVoxelKey(point, resolution);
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