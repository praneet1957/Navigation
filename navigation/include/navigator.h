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
#include <mutex>
#include <condition_variable>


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
        std::thread visualizer_thread_;
        std::mutex map_mutex_;
        std_msgs::msg::Header map_header_;
        bool map_ready_ = false;
        std::mutex stop_mutex_;
        std::condition_variable stop_cv_;

        void runVisualizer();
        bool waitForStop(int period_ms);
        Voxel3D map_center_;
        float resolution_;
        float range_;
        int octree_depth_;

        std::atomic<bool> flg_run_mapper_{false};
        Transformation robot_T_lidar_ = Transformation::Identity();





};

#endif 