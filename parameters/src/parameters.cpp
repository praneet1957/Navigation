#include "parameters.h"

#include <stdexcept>

std::shared_ptr<Parameter> Parameter::params_ = nullptr;

std::shared_ptr<Parameter> Parameter::getInstance() {
    if (!params_) {
        params_ = std::make_shared<Parameter>();
    }
    return params_;
}

Parameter::Parameter()
        : comm_config_file_(COMM_CONFIG_FILE),
            resolution_(0.1f),
            range_(20.0f),
            step_(Vec3D::Ones()),
            octree_depth_(10),
            map_center_(Voxel3D::Zero()),
            map_bounds_(20.0f, 20.0f, 10.0f),
            log_odds_free_(-0.4f),
            log_odds_occupied_(0.85f),
            robot_T_lidar_(Transformation::Identity()),
            mapper_period_ms_(100),
            visualizer_history_depth_(1) {
    init();
}

void Parameter::init() {
    loadParameters();
}

void Parameter::loadParameters() {
    loadFromYAML(comm_config_file_);    
}

void Parameter::loadFromYAML(const std::string& filename) {
    try {
        YAML::Node config = YAML::LoadFile(filename);

        const auto& topics = config["topics"];
        odometry_topic_ = topics["odometry"].as<std::string>();
        imu_topic_ = topics["imu"].as<std::string>();
        joint_states_topic_ = topics["joint_states"].as<std::string>(joint_states_topic_);
        left_wheel_joint_ = topics["left_wheel_joint"].as<std::string>(left_wheel_joint_);
        right_wheel_joint_ = topics["right_wheel_joint"].as<std::string>(right_wheel_joint_);
        pointcloud_topic_ = topics["points"].as<std::string>();
        octree_topic_ = topics["octree"].as<std::string>();
        goal_topic_ = topics["goal"].as<std::string>("/goal_pose");
        cmd_vel_topic_ = topics["cmd_vel"].as<std::string>("/cmd_vel");
        cmd_vel_frame_ = topics["cmd_vel_frame"].as<std::string>("base_footprint");
        corrected_odom_topic_ = topics["odom_corrected"].as<std::string>(corrected_odom_topic_);
        corrected_odom_frame_ = topics["odom_corrected_frame"].as<std::string>(corrected_odom_frame_);
        odom_buffer_size_ = topics["odom_buffer_size"].as<int>(odom_buffer_size_);
        if (odom_buffer_size_ < 2) {
            // Interpolation needs a message on each side of the cloud stamp.
            throw std::runtime_error("odom_buffer_size must be at least 2");
        }

        const auto& map = config["map"];
        resolution_ = map["resolution"].as<float>();
        range_ = map["range"].as<float>();
        octree_depth_ = map["octree_depth"].as<int>();
        const auto map_center = map["center_voxels"].as<std::vector<int>>();
        const auto map_bounds = map["bounds_m"].as<std::vector<float>>();
        if (map_center.size() != 3 || map_bounds.size() != 3 ||
            resolution_ <= 0.0f || range_ <= 0.0f ||
            octree_depth_ <= 0 || octree_depth_ >= 31) {
            throw std::runtime_error("Invalid map settings in YAML");
        }
        map_center_ = Voxel3D(map_center[0], map_center[1], map_center[2]);
        map_bounds_ = Vec3D(map_bounds[0], map_bounds[1], map_bounds[2]);

        const auto& ray = config["ray"];
        const auto ray_step = ray["step"].as<std::vector<float>>();
        if (ray_step.size() != 3 || ray_step[0] <= 0.0f ||
            ray_step[1] <= 0.0f || ray_step[2] <= 0.0f) {
            throw std::runtime_error("Invalid ray step in YAML");
        }
        step_ = Vec3D(ray_step[0], ray_step[1], ray_step[2]);

        const auto& occupancy = config["occupancy"];
        log_odds_free_ = occupancy["log_odds_free"].as<float>();
        log_odds_occupied_ = occupancy["log_odds_occupied"].as<float>();

        const auto tsdf = config["tsdf"];
        if (tsdf) {
            tsdf_truncation_distance_ = tsdf["truncation_distance_m"].as<float>(0.2f);
            tsdf_measurement_weight_  = tsdf["measurement_weight"].as<float>(1.0f);
            tsdf_max_weight_ = tsdf["max_weight"].as<float>(100.0f);
        }
        if (!std::isfinite(tsdf_truncation_distance_) || tsdf_truncation_distance_ <= 0.0f ||
            !std::isfinite(tsdf_measurement_weight_) || tsdf_measurement_weight_ <= 0.0f ||
            !std::isfinite(tsdf_max_weight_) || tsdf_max_weight_ <= 0.0f ||
            tsdf_measurement_weight_ > tsdf_max_weight_) {
            throw std::runtime_error("Invalid TSDF settings: values must be finite and positive, "
                                     "and measurement_weight must not exceed max_weight");
        }
        const auto esdf = config["esdf"];
        if (esdf) {
            esdf_max_distance_ = esdf["max_distance_m"].as<float>(2.0f);
        }
        if (!std::isfinite(esdf_max_distance_) || esdf_max_distance_ < tsdf_truncation_distance_) {
            throw std::runtime_error("Invalid ESDF settings: max_distance_m must be finite and "
                                     "at least tsdf.truncation_distance_m");
        }
        const auto elevation = config["elevation"];
        if (elevation) {
            mahalonobis_distance_threshold_ =
                elevation["mahalanobis_distance_threshold"].as<float>(2.5f);
            point_variance_scan_ = elevation["point_variance_scan"].as<float>(9.0e-6f);
            multi_height_noise_ = elevation["multi_height_noise"].as<float>(9.0e-7f);
        }
        if (!std::isfinite(mahalonobis_distance_threshold_) || mahalonobis_distance_threshold_ <= 0.0f ||
            !std::isfinite(point_variance_scan_) || point_variance_scan_ <= 0.0f ||
            !std::isfinite(multi_height_noise_) || multi_height_noise_ < 0.0f) {
            throw std::runtime_error("Invalid elevation settings in YAML");
        }

        const auto& sensor = config["sensor"];
        const auto translation = sensor["robot_to_lidar_translation_m"].as<std::vector<float>>();
        const auto rotation = sensor["robot_to_lidar_rpy_rad"].as<std::vector<float>>();
        if (translation.size() != 3 || rotation.size() != 3) {
            throw std::runtime_error("Sensor extrinsic vectors must have 3 values");
        }
        const Eigen::AngleAxisf roll(rotation[0], Vec3D::UnitX());
        const Eigen::AngleAxisf pitch(rotation[1], Vec3D::UnitY());
        const Eigen::AngleAxisf yaw(rotation[2], Vec3D::UnitZ());
        robot_T_lidar_ = Transformation::Identity();
        robot_T_lidar_.block<3, 3>(0, 0) = (yaw * pitch * roll).toRotationMatrix();
        robot_T_lidar_.block<3, 1>(0, 3) =
            Vec3D(translation[0], translation[1], translation[2]);

        const auto robot = config["robot"];
        robot_height_ = robot ? robot["height_m"].as<float>(0.0f) : 0.0f;
        if (!std::isfinite(robot_height_) || robot_height_ < 0.0f) {
            throw std::runtime_error("Robot height must be finite and non-negative");
        }
        if (robot) {
            clear_robot_footprint_ = robot["clear_footprint"].as<bool>(true);
            robot_length_ = robot["length_m"].as<float>(0.281f);
            robot_width_ = robot["width_m"].as<float>(0.306f);
            robot_ground_clearance_ = robot["ground_clearance_m"].as<float>(0.05f);
        }
        if (!std::isfinite(robot_length_) || robot_length_ <= 0.0f ||
            !std::isfinite(robot_width_) || robot_width_ <= 0.0f ||
            !std::isfinite(robot_ground_clearance_) || robot_ground_clearance_ < 0.0f) {
            throw std::runtime_error("Robot length and width must be positive, "
                                     "ground clearance non-negative");
        }

        const auto planner = config["planner"];
        if (planner) {
            max_traversal_height_ = planner["max_traversal_height_m"].as<float>(0.5f);
            min_obstacle_distance_ = planner["min_obstacle_distance_m"].as<float>(0.5f);
            const auto a_star = planner["a_star"];
            if (a_star) {
                a_star_height_weight_ = a_star["height_weight"].as<float>(1.0f);
                a_star_distance_weight_ = a_star["distance_weight"].as<float>(1.0f);
                a_star_neighbor_distance_weight_ =
                    a_star["neighbor_distance_weight"].as<float>(1.0f);
            }
        }
        if (!std::isfinite(max_traversal_height_) || max_traversal_height_ <= 0.0f ||
            !std::isfinite(min_obstacle_distance_) || min_obstacle_distance_ < 0.0f ||
            !std::isfinite(a_star_height_weight_) || a_star_height_weight_ < 0.0f ||
            !std::isfinite(a_star_distance_weight_) || a_star_distance_weight_ < 0.0f ||
            !std::isfinite(a_star_neighbor_distance_weight_) ||
            a_star_neighbor_distance_weight_ < 0.0f) {
            throw std::runtime_error("Invalid planner settings: max_traversal_height_m must be "
                                     "positive, other values finite and non-negative");
        }

        const auto& navigation = config["navigation"];
        mapper_period_ms_ = navigation["mapper_period_ms"].as<int>();
        if (mapper_period_ms_ <= 0) {
            throw std::runtime_error("Mapper period must be positive");
        }
        planner_period_ms_ = navigation["planner_period_ms"].as<int>(1000);
        if (planner_period_ms_ <= 0) {
            throw std::runtime_error("Planner period must be positive");
        }
        goal_publish_interval_sec_ = navigation["goal_publish_interval_sec"].as<double>(1.0);
        if (!std::isfinite(goal_publish_interval_sec_) || goal_publish_interval_sec_ < 0.0) {
            throw std::runtime_error("Goal publish interval must be finite and non-negative");
        }

        replan_period_sec_ = navigation["replan_period_sec"].as<double>(replan_period_sec_);
        if (!std::isfinite(replan_period_sec_) || replan_period_sec_ <= 0.0) {
            throw std::runtime_error("Replan period must be positive");
        }

        controller_period_ms_ = navigation["controller_period_ms"].as<int>(100);
        if (controller_period_ms_ <= 0) {
            throw std::runtime_error("Controller period must be positive");
        }

        const auto controller = config["controller"];
        if (controller) {
            const auto dwa = controller["dwa"];
            if (dwa) {
                min_linear_vel_              = dwa["min_linear_vel"].as<float>(min_linear_vel_);
                max_linear_vel_              = dwa["max_linear_vel"].as<float>(max_linear_vel_);
                max_angular_vel_             = dwa["max_angular_vel"].as<float>(max_angular_vel_);
                max_linear_accel_            = dwa["max_linear_accel"].as<float>(max_linear_accel_);
                max_angular_accel_           = dwa["max_angular_accel"].as<float>(max_angular_accel_);
                linear_velocity_resolution_  = dwa["linear_velocity_resolution"].as<float>(linear_velocity_resolution_);
                angular_velocity_resolution_ = dwa["angular_velocity_resolution"].as<float>(angular_velocity_resolution_);
                dwa_planning_horizon_        = dwa["planning_horizon_sec"].as<float>(dwa_planning_horizon_);
                goal_achieved_threshold_     = dwa["goal_achieved_threshold_m"].as<float>(goal_achieved_threshold_);
                lookahead_distance_          = dwa["lookahead_distance_m"].as<float>(lookahead_distance_);
                heading_cost_                = dwa["heading_cost"].as<float>(heading_cost_);
                distance_cost_               = dwa["distance_cost"].as<float>(distance_cost_);
                forward_cost_                = dwa["forward_cost"].as<float>(forward_cost_);
            }
        }
        if (!(min_linear_vel_ <= max_linear_vel_) || !(max_angular_vel_ > 0.0f) ||
            !(max_linear_accel_ > 0.0f) || !(max_angular_accel_ > 0.0f) ||
            !(linear_velocity_resolution_ > 0.0f) || !(angular_velocity_resolution_ > 0.0f) ||
            !(dwa_planning_horizon_ > 0.0f) || !(goal_achieved_threshold_ > 0.0f) ||
            !(lookahead_distance_ > 0.0f) ||
            !(heading_cost_ >= 0.0f) || !(distance_cost_ >= 0.0f) || !(forward_cost_ >= 0.0f)) {
            throw std::runtime_error("Invalid DWA controller settings: limits, resolutions, horizon and "
                                     "goal threshold must be positive, costs non-negative");
        }

        const auto scan_matcher = config["scan_matcher"];
        if (scan_matcher) {
            scan_match_max_iters_  = scan_matcher["max_iterations"].as<int>(scan_match_max_iters_);
            scan_match_min_points_ = scan_matcher["min_points"].as<int>(scan_match_min_points_);
            scan_match_damping_    = scan_matcher["damping"].as<float>(scan_match_damping_);
            scan_match_convergence_translation_ =
                scan_matcher["convergence_translation_m"].as<float>(scan_match_convergence_translation_);
            scan_match_convergence_rotation_ =
                scan_matcher["convergence_rotation_rad"].as<float>(scan_match_convergence_rotation_);
        }
        if (scan_match_max_iters_ <= 0 ||
            scan_match_min_points_ < 6 || !(scan_match_damping_ >= 0.0f) ||
            !(scan_match_convergence_translation_ > 0.0f) ||
            !(scan_match_convergence_rotation_ > 0.0f)) {
            throw std::runtime_error("Invalid scan matcher settings: iterations and "
                                     "convergence thresholds must be positive, min_points >= 6, "
                                     "damping non-negative");
        }

        visualizer_period_ms_ = config["visualizer"]["period_ms"].as<int>(2000);
        if (visualizer_period_ms_ <= 0) {
            throw std::runtime_error("Visualizer period must be positive");
        }

        visualizer_history_depth_ = config["visualizer"]["history_depth"].as<int>();
        if (visualizer_history_depth_ <= 0) {
            throw std::runtime_error("Visualizer history depth must be positive");
        }
        
        std::cout << "Loaded parameters from " << filename << std::endl;
    } catch (const std::exception& e) {
        throw std::runtime_error("Error loading parameters from YAML '" +
                                 filename + "': " + e.what());
    }
}
