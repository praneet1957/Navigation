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
        pointcloud_topic_ = topics["points"].as<std::string>();
        octree_topic_ = topics["octree"].as<std::string>();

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

#if MAPPER_BACKEND==1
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
#endif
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

        const auto& navigation = config["navigation"];
        mapper_period_ms_ = navigation["mapper_period_ms"].as<int>();
        if (mapper_period_ms_ <= 0) {
            throw std::runtime_error("Mapper period must be positive");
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
