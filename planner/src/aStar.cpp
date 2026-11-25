#include "aStar.h"

std::shared_ptr<AStar> AStar::planner_ = nullptr;

AStar::AStar() : BasePlanner() {
    params_                   = Parameter::getInstance();
    resolution_               = params_->getResolution();
    height_weight_            = params_->getAStarHeightWeight();
    distance_weight_          = params_->getAStarDistanceWeight();
    neighbor_distance_weight_ = params_->getAStarNeighborDistanceWeight();
    max_traversal_height_     = params_->getMaxTraversalHeight();
    min_obstacle_distance_    = params_->getMinObstacleDistance();
    map_bounds_               = (params_->getMapBounds() / resolution_).cast<int>();
}

bool AStar::planPath(const std::unordered_map<VoxelKey, std::pair<float,float>, VoxelKeyHash>& map, const Point3D& start, const Point3D& goal, const bool flg_new_goal) {
    VoxelKey startVoxel;
    VoxelKey goalVoxel;

    startVoxel.worldToVoxelKey(start, resolution_);
    goalVoxel.worldToVoxelKey(goal, resolution_);

    startVoxel = VoxelKey(startVoxel.getX(), startVoxel.getY(), 0);  
    goalVoxel  = VoxelKey(goalVoxel.getX(),  goalVoxel.getY(),  0);

    bool neighbor_not_in_map = false;
    bool current_not_in_map = false;
    std::priority_queue<Node, std::vector<Node>, CompareF> open_set;
    std::unordered_map<VoxelKey, float, VoxelKeyHash> g_score;
    std::unordered_map<VoxelKey, VoxelKey, VoxelKeyHash> parent_node;
    std::unordered_map<VoxelKey, float, VoxelKeyHash> est_height;
    std::vector<VoxelKey> neighbors;

    // Out of Bounds 
    if (map.find(goalVoxel) == map.end() ) {
        if (std::abs(goalVoxel.getX()) > map_bounds_.x() || std::abs(goalVoxel.getY()) > map_bounds_.y() || std::abs(goalVoxel.getZ()) > map_bounds_.z()){
            return false;
        }
    } else {
        if (map.at(goalVoxel).second < 0.0) return false;  // Obstacle
    }

    g_score[startVoxel] = 0;
    open_set.push({startVoxel, 0, heuristic(startVoxel, goalVoxel)});

    while (!open_set.empty()) {
        Node current = open_set.top();
        open_set.pop();

        if (current.key.getX() == goalVoxel.getX() && current.key.getY() == goalVoxel.getY()) {
            // Goal reached, reconstruct path
            reconstructPath(parent_node, current.key, startVoxel);
            return true;
        }

        if (current.gScore > g_score[current.key])  continue;

        if (map.find(current.key) == map.end()) current_not_in_map = true;
        else current_not_in_map = false;

        current.key.getInPlaneNeighbors(map_bounds_, neighbors);
        for (const auto& neighbor_voxel : neighbors) {
            if (map.find(neighbor_voxel) == map.end()) {
                neighbor_not_in_map = true;
                if (est_height.find(neighbor_voxel) == est_height.end() && !current_not_in_map) {
                    est_height[neighbor_voxel] = map.at(current.key).first;
                }
            } else neighbor_not_in_map = false;

            if (!neighbor_not_in_map && !current_not_in_map){
                if ((std::abs(map.at(current.key).first - map.at(neighbor_voxel).first) > max_traversal_height_) || (map.at(neighbor_voxel).second < min_obstacle_distance_)) {
                    // std::cout<<"height difference"<<std::abs(map.at(neighbor_voxel).second)<<std::endl;
                    continue; // Skip if height difference exceeds threshold
                }
            } else {
                if (!(current_not_in_map)){
                    if (est_height.find(current.key) != est_height.end()) {
                        if ((std::abs(est_height.at(current.key) - est_height.at(neighbor_voxel)) > max_traversal_height_)) {
                            continue; 
                        }
                    }
                }
            } 

            int tentative_gScore = current.gScore + computeEdgeScore(map, current.key, neighbor_voxel, neighbor_not_in_map, current_not_in_map);
            int total_fScore = tentative_gScore + heuristic(neighbor_voxel, goalVoxel);

            auto it = g_score.find(neighbor_voxel);
            if (it == g_score.end() || tentative_gScore < it->second) {
                g_score[neighbor_voxel] = tentative_gScore;
                open_set.push({neighbor_voxel, tentative_gScore, total_fScore}); // Lazy way of doing this
                parent_node[neighbor_voxel] = current.key;
            }
        }    
    }
    return false;
}

int AStar::heuristic(const VoxelKey& a, const VoxelKey& b) {
    // Using Manhattan distance as heuristic
    Point3D pt1;
    Point3D pt2;

    a.keyToCenter(pt1, resolution_);
    b.keyToCenter(pt2, resolution_);
    Point3D disp = pt1 - pt2;

    return disp.norm() * 100;
}

void AStar::reconstructPath(const std::unordered_map<VoxelKey, VoxelKey, VoxelKeyHash>& parent_node, const VoxelKey& current, const VoxelKey& startVoxel) {
    path_.clear();
    VoxelKey nodeVoxel = current;
    while (!(nodeVoxel == startVoxel)) {
        path_.push_back(nodeVoxel);
        nodeVoxel = parent_node.at(nodeVoxel);
    }
    path_.push_back(startVoxel);
    std::reverse(path_.begin(), path_.end());
}

int AStar::computeEdgeScore(const std::unordered_map<VoxelKey, std::pair<float,float>, VoxelKeyHash>& map, const VoxelKey& current, const VoxelKey& neighbor, const bool neighbor_not_in_map, const bool current_not_in_map) {
    float height_difference = 0.0;
    float neighbor_distance = 0.0;
    
    if(!neighbor_not_in_map && !current_not_in_map) height_difference = (std::abs(map.at(current).first - map.at(neighbor).first));
    
    // Clearance penalty: 0 once the cell is at least clearance_margin_ from the nearest
    // obstacle, rising linearly as it gets closer, so large distances are cheap.
    float clearance_margin_ = 0.5f;
    if(!neighbor_not_in_map) {
        const float obstacle_distance = map.at(neighbor).second;
        neighbor_distance = std::max(1 - obstacle_distance / clearance_margin_ , 0.0f );
    } else {
        neighbor_distance = 0.5; 
    }

    Point3D pt1;
    Point3D pt2;

    current.keyToCenter(pt1, resolution_);
    neighbor.keyToCenter(pt2, resolution_);
    Point3D disp = pt1 - pt2;

    return (distance_weight_ * disp.norm() * resolution_ + height_weight_ * height_difference + neighbor_distance_weight_ * neighbor_distance) * 100;
}
