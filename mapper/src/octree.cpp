#include "octree.h"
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

void Octree::getLeaves(std::vector<OctreeLeaf>& leaves) const {
    leaves.clear();
    if (!root_ || octree_depth_ <= 0) {
        return;
    }

    struct Entry {
        const OctreeNode* node;
        int depth;
        int min_x;
        int min_y;
        int min_z;
        int size;
    };

    const int root_size = 1 << octree_depth_;
    std::vector<Entry> pending;
    pending.reserve(static_cast<std::size_t>(octree_depth_) * 7 + 1);
    pending.push_back({root_.get(), 0,
                       map_center_.x() - root_size / 2,
                       map_center_.y() - root_size / 2,
                       map_center_.z() - root_size / 2,
                       root_size});

    while (!pending.empty()) {
        const Entry entry = pending.back();
        pending.pop_back();

        if (entry.depth == octree_depth_) {
            leaves.push_back({VoxelKey(entry.min_x, entry.min_y, entry.min_z),
                              entry.node->log_odds});
            continue;
        }

        const int child_size = entry.size / 2;
        for (int child_index = 0; child_index < 8; ++child_index) {
            const auto& child = entry.node->children[child_index];
            if (!child) {
                continue;
            }

            pending.push_back({
                child.get(),
                entry.depth + 1,
                entry.min_x + ((child_index & 4) ? child_size : 0),
                entry.min_y + ((child_index & 2) ? child_size : 0),
                entry.min_z + ((child_index & 1) ? child_size : 0),
                child_size});
        }
    }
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
