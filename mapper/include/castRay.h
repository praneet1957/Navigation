#ifndef CAST_RAY
#define CAST_RAY

#include <iostream>
#include <vector>
#include <cmath>
#include <unordered_set>
#include <unordered_map>
#include "utilities.h"
#include "profiler.h"
#include "parameters.h"
#include "VoxelKey.h"
#if MAPPER_BACKEND==1
    #include "tsdfVoxel.h"
#endif

class CastRay {
    public:
        CastRay();    

        ~CastRay() = default;

        // Adds keys to the supplied sets; the caller clears them between scans.
        template<typename VoxelSet>
        void castRay(const Point3D& sensor_origin, const Point3D& measured_endpoint, std::unordered_map<std::string, VoxelSet>& voxel_map);

        template<typename VoxelSet, typename VoxelClassifier>
        void traverseRay(const Point3D& sensor_origin, const Point3D& measured_endpoint, std::unordered_map<std::string, VoxelSet>& voxel_map, VoxelClassifier&& classifier);

    private:
       std::shared_ptr<Profiler> profiler_ = Profiler::getInstance();
       Vec3D step_ = Vec3D(0, 0, 0);
       std::vector<float> tMax_;
       float resolution_;
       float range_;
       float truncation_distance_ = 0.0f;
       Vec3D map_bounds_;
       int octree_depth_;
       int max_voxel_length_;
       float tsdf_weight_;
       std::shared_ptr<Parameter> params_;
       
};


#endif