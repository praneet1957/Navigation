#ifndef NAVIGATOR_H
#define NAVIGATOR_H
#include "utilities.h"
#include "profiler.h"
#include "parameters.h"
#include "comm.h"
#if MAPPER_BACKEND == 1
#include "voxbloxMap.h"
#else
#include "occupancyMap.h"
#endif
#if BUILD_VISUALIZER
#include "visualizer.h"
#endif
#include <memory>
#include <thread>
#include <atomic>
#include <chrono>
#include <mutex>
#include <condition_variable>
#include "aStar.h"


class Navigator {
    public:

        Navigator();

        ~Navigator();

        void runMapper();

        void runPlanner();

    private:
        std::shared_ptr<Profiler> profiler_ = Profiler::getInstance();
        std::shared_ptr<Parameter> params_;
        std::shared_ptr<Comm> comm_;
        std::shared_ptr<Mapper> mapper_;
        std::shared_ptr<AStar> planner_;
#if MAPPER_BACKEND == 1
        std::shared_ptr<voxbloxMap> voxblox_map_;
#endif
        std::thread mapper_thread_;
        std::thread planner_thread_;
        std::mutex stop_mutex_;
        std::mutex mapper_mutex_;
        std::condition_variable stop_cv_;

        bool waitForStop(int period_ms);
        Voxel3D map_center_;
        float resolution_;
        float range_;
        int octree_depth_;

        std::atomic<bool> flg_run_mapper_{false};
        std::atomic<bool> flg_run_planner_{false};
        Transformation robot_T_lidar_ = Transformation::Identity();





};

#endif 