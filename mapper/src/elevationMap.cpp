#include "elevationMap.h"

// std::shared_ptr<ElevationMap> elevation_map_ = nullptr;

// std::shared_ptr<ElevationMap> getInstance(){
//    if (elevation_map_) return elevation_map_;

//    elevation_map_ = std::make_shared<ElevationMap>();
//    return elevation_map_;
// }

ElevationMap::ElevationMap(){
    params_ = Parameter::getInstance();
    map_size_in_voxels_ = params_->getMapSizeInVoxels();
    mahalonobis_distance_threshold_ = params_->getMahalonobisDistanceThreshold();
    point_variance_ = params_->getPointVarianceScan();
    multi_height_noise_ = params_->getMultiHeightNoise();
    elevation_.resize(map_size_in_voxels_, std::vector<elevation>(map_size_in_voxels_));

}


void ElevationMap::update_elevation(const VoxelIndex x, const VoxelIndex y, const float& measured_height){
    auto& cell = elevation_[x + map_size_in_voxels_/2][y+map_size_in_voxels_/2];
    if (!cell.valid){
        cell.value = measured_height;
        cell.variance = point_variance_;
        cell.valid = true;
        return;
    }
    auto& elevation = cell.value;
    auto& variance  = cell.variance;

    const float mahalanobisDistance = std::abs(measured_height - elevation) / variance; 
    if (mahalanobisDistance > mahalonobis_distance_threshold_){
        variance += multi_height_noise_;
        return;
    }

    elevation =
          (variance * measured_height + point_variance_ * elevation) / (variance + point_variance_);
    variance = (point_variance_ * variance) / (point_variance_ + variance);
}

void ElevationMap::update_elevation_map(const  std::unordered_map<std::pair<VoxelIndex,VoxelIndex> , float, XYHash>& elevation_points){
    for (const auto& [point, height] : elevation_points){
        update_elevation(point.first, point.second, height);
    }
}


void ElevationMap::getSurfacePoints(std::vector<Point3D>& points) const {
    points.clear();
    const float resolution = params_->getResolution();
    const int offset = map_size_in_voxels_ / 2;
    for (int x = 0; x < map_size_in_voxels_; ++x) {
        for (int y = 0; y < map_size_in_voxels_; ++y) {
            const auto& cell = elevation_[x][y];
            if (cell.valid && std::isfinite(cell.value)) {
                points.emplace_back((x - offset + 0.5f) * resolution,
                                    (y - offset + 0.5f) * resolution,
                                    cell.value);
            }
        }
    }
}
