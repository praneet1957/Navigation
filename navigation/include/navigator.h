#ifndef NAVIGATOR_H
#define NAVIGATOR_H
#include "utilities.h"
#include "profiler.h"
#include "parameters.h"
#include "comm.h"
#include "occupancyMap.h"
#include "octreeVisualizer.h"
#include <memory>
#include <thread>
#include <atomic>
#include <chrono>


class Navigator {
    public:

        Navigator();

        ~Navigator();

        void runMapper();

    private:
        std::shared_ptr<Profiler> profiler_ = Profiler::getInstance();
        std::shared_ptr<Parameter> params_;
        std::shared_ptr<Comm> comm_;
        std::shared_ptr<OccupancyMap> occupancy_map_;
        std::unique_ptr<OctreeVisualizer> visualizer_;
        std::thread mapper_thread_;
        Voxel3D map_center_;
        float resolution_;
        float range_;
        int octree_depth_;

        std::atomic<bool> flg_run_mapper_{false};
        Transformation robot_T_lidar_ = Transformation::Identity();





};

#endif 