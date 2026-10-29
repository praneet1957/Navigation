#ifndef TSDF_MAP
#define TSDF_MAP

#include "utilities.h"
#include "profiler.h"
#include "parameters.h"
#include "castRay.h"


class tsdfMap {
    public:

        tsdfMap() = default;

        ~tsdfMap() = default;

        static std::shared_ptr<Mapper> getInstance() {
            if (!mapper_) {
                mapper_ = std::make_shared<tsdfMap>();
            }
            return mapper_;
        }

        void processPointCloud(const std::vector<Point3D>& point_cloud, const Transformation& world_T_sensor) override;

    private:
        std::shared_ptr<Profiler> profiler_ = Profiler::getInstance();
        std::shared_ptr<Parameter> params_;
        std::unordered_map<VoxelKey, TsdfVoxel, VoxelKeyHash> voxels;
        float truncation_distance_ = 0; 

        void transformPointCloud(const std::vector<Point3D>& point_cloud, const Transformation& world_T_sensor, std::vector<Point3D>& transformed_points);

        void mergePointCloud(const std::vector<Point3D>& point_cloud,std::vector<Point3D>& merged_point_cloud );

};

#endif