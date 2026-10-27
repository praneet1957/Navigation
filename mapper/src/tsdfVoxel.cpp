#include "tsdfVoxel.h"

tsdfVoxel::tsdfVoxel(){
    weight = 0.0;
}

tsdfVoxel::tsdfVoxel(VoxelIndex x, VoxelIndex y, VoxelIndex z, float init_weight) : VoxelKey(x,y,z) {
    weight = init_weight;
}

tsdfVoxel::tsdfVoxel(const VoxelKey& key, float initial_weight)
    : VoxelKey(key), weight(initial_weight) {}