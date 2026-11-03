#include "navigator.h"

Navigator::Navigator() {
    params_ = Parameter::getInstance();
    comm_ = Comm::getInstance();
#if MAPPER_BACKEND==0
    mapper_ = OccupancyMap::getInstance();
#if BUILD_VISUALIZER
    Visualizer::getInstance();
#endif

#elif MAPPER_BACKEND == 1
    mapper_ = voxbloxMap::getInstance();
#if BUILD_VISUALIZER
    Visualizer::getInstance();
#endif
#else
#error "No supported mapper backend selected"
#endif

    map_center_ = params_->getMapCenterInVoxels();
    resolution_ = params_->getResolution();
    range_ = params_->getRange();
    robot_T_lidar_ = params_->getRobotToLidarTransform();
    
    flg_run_mapper_ = true;
    mapper_thread_ = std::thread(&Navigator::runMapper, this);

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

}

bool Navigator::waitForStop(int period_ms) {
    std::unique_lock<std::mutex> lock(stop_mutex_);
    return stop_cv_.wait_for(lock, std::chrono::milliseconds(period_ms),
                            [this] { return !flg_run_mapper_.load(); });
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
#if BUILD_VISUALIZER
                std_msgs::msg::Header header;
                header.stamp = pointcloud->header.stamp;
                header.frame_id = odometry->header.frame_id;
                Visualizer::getInstance().setMappingHeader(header);
#endif
                profiler_->start("processPointCloud");
                mapper_->processPointCloud(points, world_T_lidar);
                profiler_->stop("processPointCloud");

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


