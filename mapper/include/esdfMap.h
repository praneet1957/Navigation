#ifndef ESDF_MAP
#define ESDF_MAP

#include "utilities.h"
#include "baseMapper.h"
#include "castRay.h"
#include "parameters.h"
#include "VoxelKey.h"
#include "tsdfVoxel.h"
#include "esdfVoxel.h"
#include <unordered_map>
#include <queue>

class esdfMap : public Mapper {
    public:

        esdfMap();

        ~esdfMap() = default;

        static std::shared_ptr<esdfMap> getInstance() {
            if (!esdf_map_) {
                esdf_map_ = std::make_shared<esdfMap>();
            }
            return esdf_map_;
        }

        void processPointCloud(const std::vector<Point3D>& point_cloud, const Transformation& world_T_sensor) override;

        void update(const std::unordered_map<VoxelKey, tsdfVoxel, VoxelKeyHash>& tsdf_map);

        void getSurface(const std::unordered_map<VoxelKey, float, VoxelKeyHash>& updated_tsdf_surface_map, std::unordered_map<VoxelKey, std::pair<float,float>, VoxelKeyHash>& updated_esdf_surface_map);

        const std::unordered_map<VoxelKey, esdfVoxel, VoxelKeyHash>& getVoxels() const {
            return voxels_;
        }

        void getSurfaceMap(std::unordered_map<VoxelKey, std::pair<float,float>, VoxelKeyHash>& surface_map) const {
            surface_map = surface_;
        }

    private:
        // std::shared_ptr<Profiler> profiler_ = Profiler::getInstance();
        std::shared_ptr<Parameter> params_;
        std::unordered_map<VoxelKey, esdfVoxel, VoxelKeyHash> voxels_;
        // the pair <float,float> is <height, distance>
        std::unordered_map<VoxelKey, std::pair<float,float>, VoxelKeyHash> surface_;

        static std::shared_ptr<esdfMap> esdf_map_;
        CastRay cast_ray_;
        float resolution_ = 0.0f;
        float truncation_distance_ = 0;
        float max_distance_ = 0.0f; // d_max: initial and reset value for free voxels.
        std::queue<VoxelKey> lower_queue_;
        std::queue<VoxelKey> raise_queue_;
        std::unordered_set<VoxelKey, VoxelKeyHash> lower_pending_;
        std::unordered_set<VoxelKey, VoxelKeyHash> raise_pending_;
        Eigen::Vector3i map_bounds_ ;
        std::array<float, 3> step_cost_;
        // Queue pops in the current update(), reset at the start of each call.
        // std::size_t raise_pops_ = 0;
        // std::size_t lower_pops_ = 0;

        void insertLower(const esdfVoxel& vox){
            if (lower_pending_.insert(vox).second) {
                lower_queue_.push(vox);
            }
        }

        void insertRaise(const esdfVoxel& vox){
            if (raise_pending_.insert(vox).second) {
                raise_queue_.push(vox);
            }
        }

        bool isFixed(const tsdfVoxel& vox){
            float d = vox.getDistance();
            return (std::abs(d) < truncation_distance_) ;
        }

        bool isFixed(const esdfVoxel& vox){
            float d = vox.getDistance();
            return (std::abs(d) < truncation_distance_) ;
        }

        void insertNeighboursLower(const esdfVoxel& vox){
            std::vector<Neighbor> neighbors;
            vox.getNeighbors(map_bounds_, neighbors);
            for (const auto& neighbor_vox : neighbors){
                auto it = voxels_.find(neighbor_vox.first);
                if (it != voxels_.end()) insertLower(it->second);
            }
        }

        void processRaiseQueue();

        void processLowerQueue();


};



#endif 