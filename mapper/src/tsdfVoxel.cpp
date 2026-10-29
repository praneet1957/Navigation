#include "tsdfVoxel.h"



tsdfVoxel::tsdfVoxel(){
    weight = 0.0;
}

tsdfVoxel::tsdfVoxel(VoxelIndex x, VoxelIndex y, VoxelIndex z, float init_weight, float init_distance) : VoxelKey(x,y,z) {
    weight   = init_weight;
    distance = init_distance;
}

tsdfVoxel::tsdfVoxel(const VoxelKey& key, float initial_weight, float init_distance)
    : VoxelKey(key), weight(initial_weight) , distance(init_distance){}

void tsdfVoxel::updateVoxel(const float& observed_tsdf, const float& observed_weight){
    if (!std::isfinite(observed_tsdf) || !std::isfinite(observed_weight) || observed_weight <= 0.0f) return;
    const float total_weight = weight + observed_weight;
    distance = (weight * distance + observed_weight * observed_tsdf) / total_weight;
    weight = std::min(total_weight, Parameter::getInstance()->getTsdfMaxWeight());
}
