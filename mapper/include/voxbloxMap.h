#ifndef VOX_BLOX_H
#define VOX_BLOX_H

#include "tsdfVoxel.h"
#include "esdfVoxel.h"
#include "tsdfMap.h"
#include "esdfMap.h"

class voxbloxMap : public Mapper  {
    public:
        voxbloxMap();

        ~voxbloxMap() = default; 

        static std::shared_ptr<Mapper> getInstance(){
            if (mapper_ == nullptr){
                mapper_ = std::make_shared<voxbloxMap>();
            }

            return mapper_;
        }

        void processPointCloud(const std::vector<Point3D>& point_cloud, const Transformation& world_T_sensor) override;

    private:
        std::shared_ptr<Profiler> profiler_ = Profiler::getInstance();
        std::shared_ptr<Parameter> params_;
        std::shared_ptr<tsdfMap> tsdf_map_;
        std::shared_ptr<esdfMap> esdf_map_;
        CastRay cast_ray_;
        float resolution_ = 0.0f;
        float truncation_distance_ = 0; 

};

#endif