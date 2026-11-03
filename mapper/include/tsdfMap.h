#ifndef TSDF_MAP
#define TSDF_MAP

#include "utilities.h"
#include "profiler.h"
#include "parameters.h"
#include "castRay.h"
#include "baseMapper.h"
#include "tsdfVoxel.h"


class tsdfMap : public Mapper {
    public:

        tsdfMap();

        ~tsdfMap() override = default;

        static std::shared_ptr<tsdfMap> getInstance() {
            if(!tsdf_map_){
                tsdf_map_ = std::make_shared<tsdfMap>();
            }
            return tsdf_map_;
        }

        void processPointCloud(const std::vector<Point3D>& point_cloud, const Transformation& world_T_sensor) override;

        void update(std::unordered_map<std::string, TsdfVoxelKeySet>& voxel_map,  std::unordered_map<VoxelKey, tsdfVoxel, VoxelKeyHash>& updated_tsdf_voxel_map);

    private:
        std::shared_ptr<Profiler> profiler_ = Profiler::getInstance();
        std::shared_ptr<Parameter> params_;
        static std::shared_ptr<tsdfMap> tsdf_map_;
        std::unordered_map<VoxelKey, tsdfVoxel, VoxelKeyHash> voxels;
        CastRay cast_ray_;
        float resolution_ = 0.0f;
        float truncation_distance_ = 0;

};

#endif