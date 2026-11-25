#include "navigator.h"

Navigator::Navigator() {
    params_ = Parameter::getInstance();
    comm_ = Comm::getInstance();
    estimator_ = EKF::getInstance();

#if MAPPER_BACKEND==0
    mapper_ = OccupancyMap::getInstance();
#if BUILD_VISUALIZER
    Visualizer::getInstance();
#endif

#elif MAPPER_BACKEND == 1
    mapper_ = voxbloxMap::getInstance();
    voxblox_map_ = std::static_pointer_cast<voxbloxMap>(mapper_);
    planner_ = AStar::getInstance();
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
#if MAPPER_BACKEND == 1
    // The planner reads the ESDF surface, which only the TSDF/ESDF backend provides.
    flg_run_planner_ = true;
    planner_thread_ = std::thread(&Navigator::runPlanner, this);
#endif
    controller_ = DWAController::getInstance();
    // Set the flag before starting the thread, or the loop can see false and exit at once.
    flg_run_controller_ = true;
    control_thread_ = std::thread(&Navigator::runController, this);

}

Navigator::~Navigator() {
    {
        std::lock_guard<std::mutex> lock(stop_mutex_);
        flg_run_mapper_.store(false);
        flg_run_planner_.store(false);
        flg_run_controller_.store(false);
    }
    stop_cv_.notify_all();
    if (mapper_thread_.joinable()) {
        mapper_thread_.join();
    }
    if (planner_thread_.joinable()) {
        planner_thread_.join();
    }
    if (control_thread_.joinable()) {
        control_thread_.join();
    }
    // Leave the robot stopped rather than holding the last command.
    comm_->publishVelocity(0.0f, 0.0f);

}

bool Navigator::waitForStop(int period_ms) {
    std::unique_lock<std::mutex> lock(stop_mutex_);
    return stop_cv_.wait_for(lock, std::chrono::milliseconds(period_ms),
                            [this] { return !flg_run_mapper_.load(); });
}

void Navigator::runMapper() {
    std::vector<Point3D> points;
    Transformation world_T_robot;
    Transformation scan_transformation;
    Eigen::Matrix<float, 6, 6> covariance;
    Twist robot_twist;

    while (flg_run_mapper_.load()) {
        try {

            if (waitForStop(params_->getMapperPeriodMs())) {
                break;
            }

            // auto odometry = comm_->getOdometry();
            auto pointcloud = comm_->getPointCloud();
            // if (!odometry || !pointcloud) {
            //     RCLCPP_WARN_THROTTLE(
            //         comm_->get_logger(), *comm_->get_clock(), 5000,
            //         "Waiting for %s%s",
            //         odometry ? "" : "odometry",
            //         (!odometry && !pointcloud) ? " and point cloud" :
            //         (pointcloud ? "" : "point cloud"));
            //     continue;
            // }

            if (!pointcloud) {
                RCLCPP_WARN_THROTTLE(comm_->get_logger(), *comm_->get_clock(), 5000,
                                     "Waiting for point cloud");
                continue;
            }

            profiler_->start("odometryToPose");
            if(!estimator_->getPoseAt(world_T_robot, rclcpp::Time(pointcloud->header.stamp).seconds())){
                std::cout<<"Odometry not present"<<std::endl;
                continue;
            }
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

            // obtain scan match
            profiler_->start("ScanMatching");
            if (scan_localizer_.match(points, world_T_lidar, scan_transformation, covariance )){
                scan_transformation = scan_transformation * robot_T_lidar_.inverse();
                estimator_->processScanMatching(scan_transformation, covariance, rclcpp::Time(pointcloud->header.stamp).seconds());
                if (estimator_->getPoseAt(world_T_robot, rclcpp::Time(pointcloud->header.stamp).seconds()))
                    world_T_lidar = world_T_robot * robot_T_lidar_;
            }
            profiler_->stop("ScanMatching");

            {
#if BUILD_VISUALIZER
                std_msgs::msg::Header header;
                header.stamp = pointcloud->header.stamp;
                // The map is built from EKF poses, so it lives in the corrected frame.
                header.frame_id = params_->getCorrectedOdomFrame();
                Visualizer::getInstance().setMappingHeader(header);
#endif
                profiler_->start("processPointCloud");
                {
                    std::unique_lock<std::mutex> lock(mapper_mutex_);
                    mapper_->processPointCloud(points, world_T_lidar);
                }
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


void Navigator::runPlanner(){
    double last_goal_published_time = -1.0; // No goal seen yet.
    bool flg_new_goal = false;
    Point3D goal_position_;
    Quaternion goal_attitude_;
    Transformation world_T_robot;
    Twist robot_twist;
    std::unordered_map<VoxelKey, std::pair<float,float>, VoxelKeyHash> surface_map;
    std::vector<VoxelKey> path;

    while(flg_run_planner_.load()){
        try{
            std::this_thread::sleep_for(std::chrono::milliseconds(params_->getPlannerPeriodMs()));
            auto goal = comm_->getGoal();
            if(!goal){
                RCLCPP_WARN_THROTTLE(
                    comm_->get_logger(), *comm_->get_clock(), 5000,
                    "Waiting for goal on %s",
                    params_->getGoalTopic().c_str());
                continue;
            }

            if (!estimator_->getLatest(world_T_robot, robot_twist)){
                std::cout<<"Odometry not present"<<std::endl;
                continue;
            }

            const Point3D start_position = world_T_robot.block<3, 1>(0, 3);

            const double goal_stamp_sec = rclcpp::Time(goal->header.stamp).seconds();
            flg_new_goal = last_goal_published_time < 0.0 ||
                           goal_stamp_sec - last_goal_published_time >=
                               params_->getGoalPublishIntervalSec();
            last_goal_published_time = goal_stamp_sec;

            poseStampedToPose(goal, goal_position_, goal_attitude_);

            {
                std::unique_lock<std::mutex> lock(mapper_mutex_);
#if MAPPER_BACKEND == 1
                // A* replans from scratch, so it always needs the full surface.
                // copyUpdatedSurfaceSnapshot (changed cells only) is for D* Lite.
                voxblox_map_->copySurfaceSnapshot(surface_map);
#else
                throw std::runtime_error("Planner requires the TSDF/ESDF backend (MAPPER_BACKEND=1)");
#endif
            }

            profiler_->start("planPath");
            const bool plan_found = planner_->planPath(surface_map, start_position, goal_position_, flg_new_goal);
            profiler_->stop("planPath");
            if (plan_found) {
                planner_->getPath(path);
                {
                    std::unique_lock<std::mutex> lk(controller_mutex_);
                    controller_->setPath(path, surface_map);
                }
            } else {
                path.clear(); // Publish an empty path so RViz drops the stale one.
                controller_->stop();
            }

#if BUILD_VISUALIZER
            // Keys -> world points, lifted just above the surface so the line is visible.
            std::vector<Point3D> world_path;
            world_path.reserve(path.size());
            for (const auto& key : path) {
                Point3D point;
                key.keyToCenter(point, resolution_);
                const auto it = surface_map.find(VoxelKey(key.getX(), key.getY(), 0));
                if (it != surface_map.end()) point.z() = it->second.first + 0.05f;
                world_path.push_back(point);
            }
            Visualizer::getInstance().publishPath(world_path);
#endif

        } catch(const std::exception& e){
            RCLCPP_WARN_THROTTLE(comm_->get_logger(), *comm_->get_clock(), 5000,
                                 "Planning update failed: %s", e.what());
        } catch(...){
            RCLCPP_WARN_THROTTLE(comm_->get_logger(), *comm_->get_clock(), 5000,
                                 "Planning update failed with an unknown error");
        }
    }
}


void Navigator::runController(){
    Transformation world_T_robot;
    Twist robot_twist;
    float v;
    float w;

    while (flg_run_controller_){
        try {
            std::this_thread::sleep_for(std::chrono::milliseconds(params_->getControllerPeriodMs()));
            auto odometry = comm_->getOdometry();

            if (!odometry) {
                RCLCPP_WARN_THROTTLE(comm_->get_logger(), *comm_->get_clock(), 5000,
                                     "Controller waiting for odometry");
                continue;
            }

            if (!estimator_->getLatest(world_T_robot, robot_twist)){
                std::cout<<"Odometry not present"<<std::endl;
                continue;
            }

            // EKF estimate -> /odom_corrected + TF odom_corrected -> odom, for RViz.
            comm_->publishCorrectedOdometry(world_T_robot, robot_twist, odometry);

            // Pose and twist come from the same message, so they're time-consistent.
            // odometryToPose(odometry, world_T_robot);
            // odometryToTwist(odometry, robot_twist);   

            profiler_->start("computeControl");
            controller_->computeControl(world_T_robot, robot_twist);
            profiler_->stop("computeControl");


            controller_->getCommands(v, w);

            comm_->publishVelocity(v, w);

        } catch (const std::exception& e) {
            RCLCPP_WARN_THROTTLE(comm_->get_logger(), *comm_->get_clock(), 5000,
                                 "Control update failed: %s", e.what());
        }
    }
}


