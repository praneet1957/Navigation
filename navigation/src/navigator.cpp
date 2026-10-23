#include "navigator.h"

Navigator::Navigator() {
    params_ = Parameter::getInstance();
    comm_ = Comm::getInstance();
#if MAPPER_BACKEND==0
    mapper_ = OccupancyMap::getInstance();
    visualizer_ = std::make_unique<OctreeVisualizer>(*comm_);

#else
#error "No supported mapper backend selected"
#endif

    map_center_ = params_->getMapCenterInVoxels();
    resolution_ = params_->getResolution();
    range_ = params_->getRange();
    robot_T_lidar_ = params_->getRobotToLidarTransform();
    
    flg_run_mapper_ = true;
    mapper_thread_ = std::thread(&Navigator::runMapper, this);
    try {
        visualizer_thread_ = std::thread(&Navigator::runVisualizer, this);
    } catch (...) {
        {
            std::lock_guard<std::mutex> lock(stop_mutex_);
            flg_run_mapper_.store(false);
        }
        stop_cv_.notify_all();
        mapper_thread_.join();
        throw;
    }
}

Navigator::~Navigator() {
    {
        std::lock_guard<std::mutex> lock(stop_mutex_);
        flg_run_mapper_.store(false);
    }
    stop_cv_.notify_all();
    if (mapper_thread_.joinable()) {
        mapper_thread_.join();
    }
    if (visualizer_thread_.joinable()) {
        visualizer_thread_.join();
    }
}

bool Navigator::waitForStop(int period_ms) {
    std::unique_lock<std::mutex> lock(stop_mutex_);
    return stop_cv_.wait_for(lock, std::chrono::milliseconds(period_ms),
                            [this] { return !flg_run_mapper_.load(); });
}

void Navigator::runVisualizer() {
    #if MAPPER_BACKEND == 0
        const auto occupancy_map = std::dynamic_pointer_cast<OccupancyMap>(mapper_);
        if (!occupancy_map) {
            RCLCPP_ERROR(comm_->get_logger(), "Occupancy visualization requires an OccupancyMap");
            return;
        }
    #endif
    std::vector<OctreeLeaf> leaves;
    std::vector<Point3D> surface_points;
    while (!waitForStop(params_->getVisualizerPeriodMs())) {
        try {
            std_msgs::msg::Header header;
            #if MAPPER_BACKEND == 0
            {
                std::lock_guard<std::mutex> lock(map_mutex_);
                if (!map_ready_) {
                    continue;
                }
                occupancy_map->getOctree().getLeaves(leaves);
                occupancy_map->getElevationMap().getSurfacePoints(surface_points);
                header = map_header_;
            }
            const auto voxel_count = visualizer_->publish(leaves, header);
            visualizer_->publishElevation(surface_points, header);
            RCLCPP_INFO_THROTTLE(
                comm_->get_logger(), *comm_->get_clock(), 5000,
                "Published %zu octree voxels", voxel_count);
            #endif
        } catch (const std::exception& e) {
            RCLCPP_WARN_THROTTLE(comm_->get_logger(), *comm_->get_clock(), 5000,
                                 "Visualization update failed: %s", e.what());
        } catch (...) {
            RCLCPP_WARN_THROTTLE(comm_->get_logger(), *comm_->get_clock(), 5000,
                                 "Visualization update failed with an unknown error");
        }
    }
}


void Navigator::runMapper() {
    std::vector<Point3D> points;
    Transformation world_T_robot;

    while (flg_run_mapper_.load()) {
        try {

            if (waitForStop(params_->getMapperPeriodMs())) {
                break;
            }

            auto odometry = comm_->getOdometry();
            auto pointcloud = comm_->getPointCloud();
            if (!odometry || !pointcloud) {
                RCLCPP_WARN_THROTTLE(
                    comm_->get_logger(), *comm_->get_clock(), 5000,
                    "Waiting for %s%s",
                    odometry ? "" : "odometry",
                    (!odometry && !pointcloud) ? " and point cloud" :
                    (pointcloud ? "" : "point cloud"));
                continue;
            }

            profiler_->start("odometryToPose");
            odometryToPose(odometry, world_T_robot);
            profiler_->stop("odometryToPose");

            Transformation world_T_lidar = world_T_robot * robot_T_lidar_;
            
            profiler_->start("pointCloudToVector");
            pointCloudToVector(pointcloud, points);
            profiler_->stop("pointCloudToVector");

            if (points.empty()) {
                RCLCPP_WARN_THROTTLE(
                    comm_->get_logger(), *comm_->get_clock(), 5000,
                    "Received an empty or invalid point cloud on %s",
                    params_->getPointCloudTopic().c_str());
                continue;
            }
            
            {
                std::lock_guard<std::mutex> lock(map_mutex_);
                map_ready_ = false;
                profiler_->start("processPointCloud");
                mapper_->processPointCloud(points, world_T_lidar);
                profiler_->stop("processPointCloud");
                map_header_.stamp = pointcloud->header.stamp;
                map_header_.frame_id = odometry->header.frame_id;
                map_ready_ = true;
            }
        } catch (const std::exception& e) {
            RCLCPP_WARN_THROTTLE(comm_->get_logger(), *comm_->get_clock(), 5000,
                                 "Mapping update failed: %s", e.what());
        } catch (...) {
            RCLCPP_WARN_THROTTLE(comm_->get_logger(), *comm_->get_clock(), 5000,
                                 "Mapping update failed with an unknown error");
        }
    }


    profiler_->printSummary(std::cout);
}


