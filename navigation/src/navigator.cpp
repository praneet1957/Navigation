#include "navigator.h"

Navigator::Navigator() {
    params_ = Parameter::getInstance();
    comm_ = Comm::getInstance();
    occupancy_map_ = OccupancyMap::getInstance();
    visualizer_ = std::make_unique<OctreeVisualizer>(*comm_);

    map_center_ = params_->getMapCenterInVoxels();
    resolution_ = params_->getResolution();
    range_ = params_->getRange();
    octree_depth_ = params_->getOctreeDepth();
    robot_T_lidar_ = params_->getRobotToLidarTransform();
    
    flg_run_mapper_ = true;
    mapper_thread_ = std::thread(&Navigator::runMapper, this);
}

Navigator::~Navigator() {
    flg_run_mapper_.store(false);
    if (mapper_thread_.joinable()) {
        mapper_thread_.join();
    }
}


void Navigator::runMapper() {
    std::vector<Point3D> points;
    Transformation world_T_robot;

    while (flg_run_mapper_.load()) {
        try {

            std::this_thread::sleep_for(
                std::chrono::milliseconds(params_->getMapperPeriodMs()));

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
            
            profiler_->start("processPointCloud");
            occupancy_map_->processPointCloud(points, world_T_lidar);
            profiler_->stop("processPointCloud");

            std_msgs::msg::Header map_header;
            map_header.stamp = pointcloud->header.stamp;
            map_header.frame_id = odometry->header.frame_id;
            const std::size_t voxel_count =
                visualizer_->publish(occupancy_map_->getOctree(), map_header);
            RCLCPP_INFO_THROTTLE(
                comm_->get_logger(), *comm_->get_clock(), 5000,
                "Published %zu octree voxels from %zu input points",
                voxel_count, points.size());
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


