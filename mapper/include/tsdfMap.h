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

        // 2.5D height map from TSDF zero crossings (positive above -> negative below),
        // taking the highest crossing in each (x, y) column.
        // surface_[VoxelKey(x, y, 0)] holds the height in metres; absent if none.
        // Recomputes surface_ for every (x, y) column touched by updated_tsdf.
        void getSurface(const std::unordered_map<VoxelKey, tsdfVoxel, VoxelKeyHash>& updated_tsdf);

        void getSurfaceMap(std::unordered_map<VoxelKey, float, VoxelKeyHash>& surface_map) const {
            surface_map = surface_;
        }

        const std::unordered_map<VoxelKey, tsdfVoxel, VoxelKeyHash>& getVoxels() const { return voxels_; }

    private:
        std::shared_ptr<Profiler> profiler_ = Profiler::getInstance();
        std::shared_ptr<Parameter> params_;
        static std::shared_ptr<tsdfMap> tsdf_map_;
        std::unordered_map<VoxelKey, tsdfVoxel, VoxelKeyHash> voxels_;
        CastRay cast_ray_;
        float resolution_ = 0.0f;
        float truncation_distance_ = 0;
        float robot_height_ = 0.0f;
        Eigen::Vector3i map_bounds_ = Eigen::Vector3i::Zero(); // Half-extents in voxels.
        // Surface height in metres per (x, y) column, keyed with z = 0.
        std::unordered_map<VoxelKey, float, VoxelKeyHash> surface_;

        void initSurface();
};

#endif