#include "esdfMap.h"
#include <cstdlib>
#include <iostream>
#include <cmath>

int main() {
    esdfMap map;
    const auto params = Parameter::getInstance();
    const float resolution = params->getResolution();
    const float seed = std::min(resolution * 0.25f, params->getTruncationDistance() * 0.25f);
    std::unordered_map<VoxelKey, tsdfVoxel, VoxelKeyHash> batch;
    const auto add = [&](int x, int y, float d) {
        VoxelKey key(x,y,0);
        batch.emplace(key, tsdfVoxel(key,1.0f,d));
    };
    add(0,0,seed);
    add(1,0,params->getTruncationDistance());
    add(2,0,params->getTruncationDistance());
    add(1,1,params->getTruncationDistance());
    for(int iteration=0;iteration<3;++iteration) {
        map.update(batch); // Must terminate even for adjacent nonfixed voxels.
        const auto& voxels = map.getVoxels();
        if (voxels.size()!=4 || !voxels.at(VoxelKey(0,0,0)).isFixed() ||
            std::abs(voxels.at(VoxelKey(0,0,0)).getDistance()-seed)>1e-5f ||
            std::abs(voxels.at(VoxelKey(2,0,0)).getDistance()-(seed+2*resolution))>1e-5f ||
            std::abs(voxels.at(VoxelKey(1,1,0)).getDistance()-(seed+std::sqrt(2.0f)*resolution))>1e-5f) {
            std::cerr << "ESDF propagation/reset regression\n";
            return EXIT_FAILURE;
        }
    }
    return EXIT_SUCCESS;
}
