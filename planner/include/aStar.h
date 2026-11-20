#ifndef ASTAR_H
#define ASTAR_H

#include "basePlanner.h"
#include <queue>
#include <algorithm>

struct Node{
    VoxelKey key;
    int gScore;
    int fScore;
};

struct CompareF {
    bool operator()(const Node& a, const Node& b) const {
        return a.fScore > b.fScore;   // '>' makes the smallest fScore come out first
    }
};

class AStar : public BasePlanner {
    public:
        AStar();

        ~AStar() override = default;

        bool planPath(const std::unordered_map<VoxelKey, std::pair<float,float>, VoxelKeyHash>& map, const Point3D& start, const Point3D& goal, const bool flg_new_goal) override;

        bool getPath(std::vector<VoxelKey>& path) override {
            path.clear();
            if (path_.empty()) {
                return false;
            }
            path = path_;
            return true;    
        }

        static std::shared_ptr<AStar> getInstance(){
            if (planner_ == nullptr){
                planner_ = std::make_shared<AStar>();
            }

            return planner_;
        }

    private:
        static std::shared_ptr<AStar> planner_;

        void reconstructPath(const std::unordered_map<VoxelKey, VoxelKey, VoxelKeyHash>& parent_node, const VoxelKey& current, const VoxelKey& startVoxel);

        int heuristic(const VoxelKey& a, const VoxelKey& b);

        int computeEdgeScore(const std::unordered_map<VoxelKey, std::pair<float,float>, VoxelKeyHash>& map, const VoxelKey& current, const VoxelKey& neighbor, const bool neighbor_not_visited, const bool current_not_in_map);

        std::shared_ptr<Parameter> params_;

        float resolution_            = 0.1f; 
        float max_traversal_height_  = 0.5f;
        float min_obstacle_distance_ = 0.5f;
        // Cells closer than this to an obstacle pay a clearance cost in the edge score.
        float clearance_margin_      = 0.5f;
        float height_weight_            = 1.0f; // Weight for height difference in edge score
        float distance_weight_          = 1.0f; // Weight for distance in edge score
        float neighbor_distance_weight_ = 1.0f; // Weight for neighbor distance in edge score
        Eigen::Vector3i map_bounds_ = Eigen::Vector3i(100, 100, 100); // Example bounds, adjust as needed
        
        std::array<Eigen::Vector3i, 8> neighbor_offsets_ = {{
            {1, 0, 0}, {-1, 0, 0}, {0, 1, 0}, {0, -1, 0},
            {1, 1, 0}, {1, -1, 0}, {-1, 1, 0}, {-1, -1, 0},
        }};

        std::vector<VoxelKey> path_;


};

#endif