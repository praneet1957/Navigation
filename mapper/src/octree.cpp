#include "octree.h"
#if BUILD_VISUALIZER
#include "visualizer.h"
#endif
#include <algorithm>
#include <vector>


bool Octree::update(const VoxelKey& key, const float& log_odds) {
    OctreeNode* current_node = root_.get();
    current_node->center = map_center_;

    recursiveUpdate(key,current_node,log_odds,0);
    return true;
}

float Octree::recursiveUpdate(const VoxelKey& key, OctreeNode* curr_node, const float& log_odds, int depth){
    if (depth == octree_depth_){
        curr_node->log_odds += log_odds;
#if BUILD_VISUALIZER
        Point3D center;
        key.keyToCenter(center, resolution_);
        Visualizer::getInstance().updateOccupancyVoxel(
            {key.getX(), key.getY(), key.getZ()}, center, curr_node->log_odds > 0.0f);
#endif
        return curr_node->log_odds;
    }

    int child_index = getChildIndex(key, curr_node->center);
    auto& child_node = curr_node->children[child_index];
    if (!child_node) {
        child_node = std::make_unique<OctreeNode>();
        if (depth + 1 < octree_depth_) {
            getChildCenter(curr_node->center, child_index,
                           depth + 1, child_node->center);
        }
    }

    curr_node->log_odds += (recursiveUpdate(key, child_node.get(), log_odds, depth+1) - curr_node->log_odds)/8;
    return curr_node->log_odds ;

}

OctreeNode* Octree::getNode(const VoxelKey& key, const int target_depth) {

    Voxel3D current_node_center = map_center_;
    OctreeNode* current_node = root_.get();

    if (!current_node) {
        return nullptr;
    }

    for (int child_depth = 1; child_depth <= target_depth; ++child_depth) {
        int child_index = getChildIndex(key, current_node_center);

        current_node = current_node->children[child_index].get();

        if (!current_node) {
            return nullptr;
        }

        if (child_depth < octree_depth_) {
            getChildCenter(current_node_center, child_index,
                           child_depth, current_node_center);
        }
    }

    return current_node;
}

bool Octree::getLogOdds(const VoxelKey& key, float& log_odds, const int target_depth) {

    OctreeNode* current_node = getNode(key, target_depth);

    if (!current_node) {
        return false;
    }

    log_odds = current_node->log_odds;
    return true;
}

bool Octree::getOccupancyProbability(const VoxelKey& key, float& probability,
                                     const int target_depth) {
    float log_odds = 0.0f;
    if (!getLogOdds(key, log_odds, target_depth)) {
        return false;
    }

    if (log_odds >= 0.0f) {
        probability = 1.0f / (1.0f + std::exp(-log_odds));
    } else {
        const float odds = std::exp(log_odds);
        probability = odds / (1.0f + odds);
    }
    return true;
}

bool Octree::updateLogLikelihood(const VoxelKeySet& unoccupied, const VoxelKeySet& occupied, const float& log_odds_free, const float& log_odds_occupied) {
    bool updated = true;
    for (const auto& key : unoccupied) {
        updated &= update(key, log_odds_free);
    }

    for (const auto& key : occupied) {
        updated &= update(key, log_odds_occupied);
    }

    return updated;

}
