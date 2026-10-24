#ifndef OCCUPANCY_MAP_H
#define OCCUPANCY_MAP_H

#include "utilities.h"
#include "profiler.h"
#include "parameters.h"
#include "VoxelKey.h"
#include "castRay.h"
#include "octree.h"
#include "elevationMap.h"
#include "baseMapper.h"


class OccupancyMap : public Mapper {
    public:
        OccupancyMap();

        ~OccupancyMap() = default;

        void processPointCloud(const std::vector<Point3D>& point_cloud, const Transformation& world_T_sensor) override;

        const ElevationMap& getElevationMap() const { return elevation_map_; }

        const Octree& getOctree() const { return octree_; }

        static std::shared_ptr<Mapper> getInstance() {
            if (!mapper_) {
                mapper_ = std::make_shared<OccupancyMap>();
            }
            return mapper_;
        }

    private:
        std::shared_ptr<Profiler> profiler_ = Profiler::getInstance();
        std::shared_ptr<Parameter> params_;
        // static std::shared_ptr<OccupancyMap> occupancy_map_;
        Octree octree_;
        CastRay cast_ray_;
        ElevationMap elevation_map_;
        float log_odds_free_;
        float log_odds_occupied_;
        float robot_height_;
        float resolution_;

        void transformPointCloud(const std::vector<Point3D>& point_cloud, const Transformation& world_T_sensor, std::vector<Point3D>& transformed_points);

        void mergePointCloud(const std::vector<Point3D>& point_cloud,std::vector<Point3D>& merged_point_cloud);
};



#endif