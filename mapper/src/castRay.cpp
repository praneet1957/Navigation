#include "castRay.h"
float inf = 100000000;

CastRay::CastRay(){
    params_     = Parameter::getInstance();
    resolution_ = params_->getResolution();
    range_      = params_->getRange();
    step_       = params_->getStep();
    map_bounds_ = params_->getMapBounds();
}

void CastRay::castRay(const Point3D& sensor_origin, const Point3D& measured_endpoint, VoxelKeySet& unoccupied, VoxelKeySet& occupied){
    Vec3D direction =  static_cast<Vec3D>(measured_endpoint - sensor_origin);
    Vec3D tMax, tDelta;
    Point3D curr_pos;
    VoxelKey startKey, endKey, currKey;
    float x, y, z;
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

    x = sensor_origin.x();
    y = sensor_origin.y();
    z = sensor_origin.z();

    if (startKey == endKey) {
        run_traversal = false;
        if ((measured_endpoint - sensor_origin).norm() <  range_) {
            occupied.insert(endKey);
        } else {
            unoccupied.insert(endKey);
        }
        return;
    }
    unoccupied.insert(startKey);

    while(run_traversal){
        if(tMax.x() < tMax.y()){
            if(tMax.x() < tMax.z()){
                x = x + resolution_*step_.x()*sign(direction.x());
                tMax.x() += tDelta.x(); 
            } else {
                z = z + resolution_*step_.z()*sign(direction.z());
                tMax.z() += tDelta.z();
            }
        } else {
            if(tMax.y() < tMax.z()){
                y = y + resolution_*step_.y()*sign(direction.y());
                tMax.y() += tDelta.y(); 
            } else {
                z = z + resolution_*step_.z()*sign(direction.z());
                tMax.z() += tDelta.z();
            }
        }

        currKey.worldToVoxelKey(x, y, z, resolution_);
        bool outside = (abs(x) > map_bounds_.x() || abs(y) > map_bounds_.y() || abs(z) > map_bounds_.z() || (measured_endpoint - sensor_origin).norm() > range_);
        if (currKey == endKey) {
            run_traversal = false;
            if ((measured_endpoint - sensor_origin).norm() < range_) {
                occupied.insert(currKey);
            } else {
                unoccupied.insert(currKey);
            }
        } else if (outside) {
            run_traversal = false;
            unoccupied.insert(currKey);
        } else {
            VoxelKey key;
            key.worldToVoxelKey(x, y, z, resolution_);
            unoccupied.insert(key);
        }   
    }
}