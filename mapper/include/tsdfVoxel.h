#ifndef TSDF_VOX
#define TSDF_VOX

#include <iostream>
#include <unordered_map>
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
            ;

        tsdfVoxel(const VoxelKey& key, float initial_weight, float init_distance);

        float getDistance() const { return distance; }
        float getWeight() const { return weight; }

        void updateVoxel(const float& observed_tsdf, const float& observed_weight, const float& max_weight) ;

        // Overwrite the distance without fusing, e.g. to force known-free space.
        void setDistance(const float d) { distance = d; }

        ~tsdfVoxel() = default;

    private:
        float weight = 0.0;
        float distance = 0.0f;

};


using TsdfVoxelKeyHash = VoxelKeyHash;
// Per-scan TSDF samples: one entry per voxel, with every ray's sample fused in
// (weighted mean distance, summed weight) instead of keeping only the first.
using TsdfVoxelMap = std::unordered_map<VoxelKey, tsdfVoxel, TsdfVoxelKeyHash>;

#endif
