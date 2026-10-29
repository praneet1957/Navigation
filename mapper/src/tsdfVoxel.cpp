#include "tsdfVoxel.h"

float max_weight = 100.0 ;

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
    float total_weight  = voxel.weight + observation_weight;
    voxel.distance      = (voxel.weight * voxel.distance + observation_weight * observed_tsdf) / total_weight;
    voxel.weight        = std::min(total_weight, max_weight);
}
