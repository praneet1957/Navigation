#ifndef OCTREE_H
#define OCTREE_H

#include "utilities.h"
#include "profiler.h"
#include "parameters.h"
#include "VoxelKey.h"
#include <array>
#include <memory>
#include <vector>

struct OctreeNode {
    std::array<std::unique_ptr<OctreeNode>, 8> children;
    Voxel3D center;
    float log_odds = 0.0f;
};

struct OctreeLeaf {
    VoxelKey key;
    float log_odds;
};


class Octree{

    public:
        Octree(){
            root_         = std::make_unique<OctreeNode>();
            params_       = Parameter::getInstance();
            resolution_   = params_->getResolution();
            octree_depth_ = params_->getOctreeDepth();
            map_center_   = params_->getMapCenterInVoxels();
        }

        ~Octree() = default;

        bool update(const VoxelKey& key, const float& log_odds);

        OctreeNode* getNode(const VoxelKey& key, const int target_depth);

        bool getLogOdds(const VoxelKey& key, float& log_odds, const int target_depth);

        bool getOccupancyProbability(const VoxelKey& key, float& probability,
                         const int target_depth);

        void getLeaves(std::vector<OctreeLeaf>& leaves) const;

        bool updateLogLikelihood(const VoxelKeySet& unoccupied, const VoxelKeySet& occupied, const float& log_odds_free, const float& log_odds_occupied);

    private:
        std::shared_ptr<Profiler> profiler_ = Profiler::getInstance();
        std::unique_ptr<OctreeNode> root_;
        std::shared_ptr<Parameter> params_;
        float resolution_;         // root size = 2^octree_depth * resolution, for octree_depth = 12, resolution = 0.01, root size = 40.96m
        int octree_depth_;
        Voxel3D map_center_;

        int getChildIndex(const VoxelKey& key, const Voxel3D& current_node_center) {
            return (key.getX() >= current_node_center.x() ? 1 : 0) << 2 |
                   (key.getY() >= current_node_center.y() ? 1 : 0) << 1 |
                   (key.getZ() >= current_node_center.z() ? 1 : 0);
        }

        void getChildCenter(const Voxel3D& current_node_center,const int child_index,const int child_depth, Voxel3D& child_center) {
            const int half_size = 1 << (octree_depth_ - 1 - child_depth);
            child_center.x() = current_node_center.x() + ((child_index & 4) ? half_size : -half_size);
            child_center.y() = current_node_center.y() + ((child_index & 2) ? half_size : -half_size);
            child_center.z() = current_node_center.z() + ((child_index & 1) ? half_size : -half_size);
        }

        float recursiveUpdate(const VoxelKey& key, OctreeNode* curr_node, const float& log_odds, int depth);


};

#endif 
