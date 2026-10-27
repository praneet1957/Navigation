#ifndef TSDF_VOX
#define TSDF_VOX

#include <iostream>
#include <unordered_set>
#include "utilities.h"
#include "parameters.h"
#include "VoxelKey.h"

class tsdfVoxel : public VoxelKey {
    public:
        tsdfVoxel();

        tsdfVoxel(VoxelIndex x, VoxelIndex y, VoxelIndex z, float init_weight);

        tsdfVoxel(VoxelIndex x, VoxelIndex y, VoxelIndex z,
                  float init_weight, float init_distance)
            : VoxelKey(x, y, z), weight(init_weight), distance(init_distance) {}

        tsdfVoxel(const VoxelKey& key, float initial_weight);

        float getDistance() const { return distance; }

        ~tsdfVoxel() = default;

        void getWeight(float& W) const {
            W = weight;
        }

    private:
        float weight = 0.0;
        float distance = 0.0f;



};


using TsdfVoxelKeyHash = VoxelKeyHash;
using TsdfVoxelKeySet = std::unordered_set<tsdfVoxel, TsdfVoxelKeyHash>;

#endif
