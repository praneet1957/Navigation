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
    #if MAPPER_BACKEND==1
        truncation_distance_ = params_->getTruncationDistance();
        tsdf_weight_ = params_->getTsdfMeasurementWeight();
    #endif
}

template<typename VoxelSet>
void CastRay::castRay(const Point3D& sensor_origin, const Point3D& measured_endpoint, std::unordered_map<std::string, VoxelSet>& voxel_map){
    Vec3D direction              = static_cast<Vec3D>(measured_endpoint - sensor_origin);
    const float range            = direction.norm();
    const bool endpoint_in_range = direction.norm() < range_;
    const bool endpoint_in_map   = std::abs(measured_endpoint.x()) < map_bounds_.x() && std::abs(measured_endpoint.y()) < map_bounds_.y() && std::abs(measured_endpoint.z()) < map_bounds_.z() ;
    const bool outside           = !endpoint_in_range || !endpoint_in_map;

    #if MAPPER_BACKEND == 0
        VoxelKey start_key, endpoint_key;
        start_key.worldToVoxelKey(sensor_origin, resolution_);
        endpoint_key.worldToVoxelKey(measured_endpoint, resolution_);
        if (start_key == endpoint_key) {
            voxel_map[endpoint_in_range ? "occupied" : "unoccupied"].insert(start_key);
            return;
        }
        voxel_map["unoccupied"].insert(start_key);
        traverseRay(sensor_origin,
                    measured_endpoint, 
                    voxel_map,
                    [&](VoxelKey& curr_key, VoxelKey& end_key , std::unordered_map<std::string, VoxelSet>& voxel_map){
                        bool run_traversal;
                        if (curr_key == end_key) {
                            run_traversal = false;
                            if (endpoint_in_range) {
                                voxel_map["occupied"].insert(curr_key);
                            } else {
                                voxel_map["unoccupied"].insert(curr_key);
                            }
                        } else if (outside) {
                            run_traversal = false;
                            voxel_map["unoccupied"].insert(curr_key);
                        } else {
                            voxel_map["unoccupied"].insert(curr_key);
                            run_traversal = true;
                        } 
                        return run_traversal;
                    }
                );

    #elif MAPPER_BACKEND == 1
        traverseRay(sensor_origin,
                    measured_endpoint, 
                    voxel_map,
                    [&](const VoxelKey& curr_key, const VoxelKey& trunc_start_key, std::unordered_map<std::string, VoxelSet>& voxel_map){
                        Point3D center;
                        curr_key.keyToCenter(center, resolution_);

                        const float sdf = range - (center - sensor_origin).dot(direction) / range;
                        if (sdf < -truncation_distance_) {
                            return false; // Beyond the band behind the surface.
                        }

                        // Store positive free-space distances clamped to truncation.
                        const float distance = std::min(sdf, truncation_distance_);
                        // Several rays can cross the same voxel in one scan: fuse
                        // each sample rather than dropping all but the first.
                        auto& tsdf = voxel_map["tsdf"];
                        float max_weight = params_->getTsdfMaxWeight();
                        auto [it, inserted] = tsdf.try_emplace(
                            curr_key, curr_key, tsdf_weight_, distance);
                        if (!inserted) {
                            it->second.updateVoxel(distance, tsdf_weight_, max_weight);
                        }

                        return true;
                    }
            );
    #else
        std::cout<<"Unknown map backend";
    #endif
}

template<typename VoxelSet, typename VoxelClassifier>
void CastRay::traverseRay(const Point3D& sensor_origin, const Point3D& measured_endpoint, std::unordered_map<std::string, VoxelSet>& voxel_map, VoxelClassifier&& classifier){
    Vec3D direction =  static_cast<Vec3D>(measured_endpoint - sensor_origin);
    Vec3D tMax, tDelta;
    Eigen::Vector3i d;
    VoxelKey start_key, end_key;
    start_key.worldToVoxelKey(sensor_origin, resolution_);
    end_key.worldToVoxelKey(measured_endpoint, resolution_);

    // Δx = direction.x × Δt

    VoxelIndex x = start_key.getX();
    VoxelIndex y = start_key.getY();
    VoxelIndex z = start_key.getZ();

    if (start_key == end_key) return;

    Point3D center;
    start_key.keyToCenter(center, resolution_);

    for (int axis = 0; axis < 3; axis++){
        float dir       = direction[axis];
        d[axis]         = step_[axis] * sign(dir);

        if (dir == 0.0) {
            tMax[axis]   = tDelta[axis] = inf; 
        } else {
            tDelta[axis] = resolution_ / std::abs(dir);
            tMax[axis]   = (0.5 * resolution_ - sign(dir)*(sensor_origin[axis] - center[axis] ))/ abs(dir);
        }
    }

    bool run_traversal = true;
    while(run_traversal){
        if(tMax.x() < tMax.y()){
            if(tMax.x() < tMax.z()){
                x += d.x();
                tMax.x() += tDelta.x(); 
            } else {
                z += d.z();
                tMax.z() += tDelta.z();
            }
        } else {
            if(tMax.y() < tMax.z()){
                y += d.y();
                tMax.y() += tDelta.y(); 
            } else {
                z += d.z();
                tMax.z() += tDelta.z();
            }
        }
        VoxelKey key(x ,y ,z);
        run_traversal = classifier(key, end_key, voxel_map);
    }
}

// Emit the supported specialization for callers in other translation units.
// Instantiating castRay also instantiates traverseRay with its local lambda.
#if MAPPER_BACKEND == 0
template void CastRay::castRay<VoxelKeySet>(
    const Point3D&, const Point3D&,
    std::unordered_map<std::string, VoxelKeySet>&);
#elif MAPPER_BACKEND == 1
template void CastRay::castRay<TsdfVoxelMap>(
    const Point3D&, const Point3D&,
    std::unordered_map<std::string, TsdfVoxelMap>&);
#endif
