#include "castRay.h"
float inf = 100000000;

CastRay::CastRay(){
    params_     = Parameter::getInstance();
    resolution_ = params_->getResolution();
    range_      = params_->getRange();
    step_       = params_->getStep();
    map_bounds_ = params_->getMapBounds();
    octree_depth_ = params_->getOctreeDepth();
    max_voxel_length_ = std::pow(2,octree_depth_-1);
}

void CastRay::castRay(const Point3D& sensor_origin, const Point3D& measured_endpoint, VoxelKeySet& unoccupied, VoxelKeySet& occupied){
    Vec3D direction =  static_cast<Vec3D>(measured_endpoint - sensor_origin);
    const bool endpoint_in_range = direction.norm() < range_;
    const bool endpoint_in_map = std::abs(measured_endpoint.x()) < map_bounds_.x() && std::abs(measured_endpoint.y()) < map_bounds_.y() && std::abs(measured_endpoint.z()) < map_bounds_.z() ; 
    const int dx =  step_.x() * sign(direction.x());
    const int dy =  step_.y() * sign(direction.y());
    const int dz =  step_.z() * sign(direction.z());
    Vec3D tMax, tDelta;
    Point3D curr_pos;
    VoxelKey startKey, endKey, currKey;
    VoxelIndex x, y, z;
    bool run_traversal = true;
    startKey.worldToVoxelKey(sensor_origin, resolution_);
    endKey.worldToVoxelKey(measured_endpoint, resolution_);

    // add logic to check if the measured end point is within the map range.
    
    // Accumulate into caller-owned scan sets; do not clear earlier rays.

    // Δx = direction.x × Δt
    tDelta.x() = direction.x() == 0 ? inf : resolution_ / std::abs(direction.x());
    tDelta.y() = direction.y() == 0 ? inf : resolution_ / std::abs(direction.y());
    tDelta.z() = direction.z() == 0 ? inf : resolution_ / std::abs(direction.z());

    startKey.keyToCenter(curr_pos, resolution_);
    tMax.x() = direction.x() == 0 ? inf : (resolution_/2 - sign(direction.x())*(sensor_origin.x() - curr_pos.x()))/direction.x()*sign(direction.x());
    tMax.y() = direction.y() == 0 ? inf : (resolution_/2 - sign(direction.y())*(sensor_origin.y() - curr_pos.y()))/direction.y()*sign(direction.y());
    tMax.z() = direction.z() == 0 ? inf : (resolution_/2 - sign(direction.z())*(sensor_origin.z() - curr_pos.z()))/direction.z()*sign(direction.z());

    x = startKey.getX();
    y = startKey.getY();
    z = startKey.getZ();

    if (startKey == endKey) {
        run_traversal = false;
        if (endpoint_in_range) {
            occupied.insert(endKey);
        } else {
            unoccupied.insert(endKey);
        }
        return;
    }
    unoccupied.insert(startKey);
    const bool outside =
            !endpoint_in_range || !endpoint_in_map;

    while(run_traversal){
        if(tMax.x() < tMax.y()){
            if(tMax.x() < tMax.z()){
                x += dx;
                tMax.x() += tDelta.x(); 
            } else {
                z += dz;
                tMax.z() += tDelta.z();
            }
        } else {
            if(tMax.y() < tMax.z()){
                y += dy;
                tMax.y() += tDelta.y(); 
            } else {
                z += dz;
                tMax.z() += tDelta.z();
            }
        }

        if (x == endKey.getX() && y == endKey.getY() && z == endKey.getZ()) {
            run_traversal = false;
            if (endpoint_in_range) {
                occupied.insert(endKey);
            } else {
                unoccupied.insert(endKey);
            }
        } else if (outside) {
            VoxelKey key(x,y,z);
            run_traversal = false;
            unoccupied.insert(key);
        } else {
            VoxelKey key(x,y,z);
            unoccupied.insert(key);
        }   
    }
}
