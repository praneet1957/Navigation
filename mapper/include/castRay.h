#ifndef CAST_RAY
#define CAST_RAY

#include <iostream>
#include <vector>
#include <cmath>
#include <unordered_set>
#include "utilities.h"
#include "profiler.h"
#include "parameters.h"
#include "VoxelKey.h"


class CastRay {
    public:
        CastRay();    

        ~CastRay() = default;

        // Adds keys to the supplied sets; the caller clears them between scans.
        void castRay(const Point3D& sensor_origin, const Point3D& measured_endpoint, VoxelKeySet& unoccupied, VoxelKeySet& occupied);


    private:
       std::shared_ptr<Profiler> profiler_ = Profiler::getInstance();
       Vec3D step_ = Vec3D(0, 0, 0);
       std::vector<float> tMax_;
       float resolution_;
       float range_;
       Vec3D map_bounds_;
       int octree_depth_;
       int max_voxel_length_;
       std::shared_ptr<Parameter> params_;
       
};

#endif