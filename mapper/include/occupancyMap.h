#ifndef OCCUPANCY_MAP_H
#define OCCUPANCY_MAP_H

#include "utilities.h"
#include "profiler.h"
#include "parameters.h"
#include "VoxelKey.h"
#include "castRay.h"
#include "octree.h"
#include "elevationMap.h"


class OccupancyMap {
    public:
        OccupancyMap();

        ~OccupancyMap() = default;

        void processPointCloud(const std::vector<Point3D>& point_cloud, const Transformation& world_T_sensor);

        const ElevationMap& getElevationMap() const { return elevation_map_; }

        const Octree& getOctree() const { return octree_; }

        static std::shared_ptr<OccupancyMap> getInstance() {
            if (!occupancy_map_) {
                occupancy_map_ = std::make_shared<OccupancyMap>();
            }
            return occupancy_map_;
        }

    private:
        std::shared_ptr<Profiler> profiler_ = Profiler::getInstance();
        std::shared_ptr<Parameter> params_;
        static std::shared_ptr<OccupancyMap> occupancy_map_;
        Octree octree_;
        CastRay cast_ray_;
        ElevationMap elevation_map_;
        float log_odds_free_;
        float log_odds_occupied_;
        float robot_height_;

        void transformPointCloud(const std::vector<Point3D>& point_cloud, const Transformation& world_T_sensor, std::vector<Point3D>& transformed_points);

};



#endif