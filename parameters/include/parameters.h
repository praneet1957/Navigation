#ifndef PARAMETERS_H
#define PARAMETERS_H


#include <string>
#include <memory>
#include <iostream>
#include <yaml-cpp/yaml.h>
#include "utilities.h"


class Parameter {
    public:
        Parameter();

        ~Parameter() = default;


        static std::shared_ptr<Parameter> getInstance();

        std::string getOdometryTopic() const { return odometry_topic_; }

        std::string getIMUTopic() const { return imu_topic_; }

        std::string getJointStatesTopic() const { return joint_states_topic_; }

        std::string getLeftWheelJoint() const { return left_wheel_joint_; }

        std::string getRightWheelJoint() const { return right_wheel_joint_; }

        std::string getPointCloudTopic() const { return pointcloud_topic_; }

        std::string getOctreeTopic() const { return octree_topic_; }

        std::string getGoalTopic() const { return goal_topic_; }

        std::string getCmdVelTopic() const { return cmd_vel_topic_; }

        std::string getCmdVelFrame() const { return cmd_vel_frame_; }

        std::string getCorrectedOdomTopic() const { return corrected_odom_topic_; }

        std::string getCorrectedOdomFrame() const { return corrected_odom_frame_; }

        // Odometry messages kept for looking up the pose at a point cloud's timestamp.
        int getOdomBufferSize() const { return odom_buffer_size_; }

        float getResolution() const { return resolution_; }

        float getRange() const { return range_; }

        float getTruncationDistance() const { return tsdf_truncation_distance_; }

        float getTsdfMeasurementWeight() const { return tsdf_measurement_weight_; }

        float getTsdfMaxWeight() const { return tsdf_max_weight_; }

        // Largest distance the ESDF propagates to (voxblox d_max); farther voxels read as this value.
        float getEsdfMaxDistance() const { return esdf_max_distance_; }

        Vec3D getStep() const { return step_; }

        int getOctreeDepth() const { return octree_depth_; }

        // Full octree width in voxels (per axis).
        int getMapSizeInVoxels() const { return 1 << octree_depth_; }

        float getMahalonobisDistanceThreshold() const { return mahalonobis_distance_threshold_; }

        float getPointVarianceScan() const { return point_variance_scan_; }

        float getMultiHeightNoise() const { return multi_height_noise_; }

        float getRobotHeight() const { return robot_height_; }

        // Robot body footprint, used to mark the space the robot occupies as free.
        bool getClearRobotFootprint() const { return clear_robot_footprint_; }

        float getRobotLength() const { return robot_length_; }

        float getRobotWidth() const { return robot_width_; }

        float getRobotGroundClearance() const { return robot_ground_clearance_; }

        Voxel3D getMapCenterInVoxels() const { return map_center_; }

        Vec3D getMapBounds() const { return map_bounds_; }

        float getLogOddsFree() const { return log_odds_free_; }

        float getLogOddsOccupied() const { return log_odds_occupied_; }

        Transformation getRobotToLidarTransform() const { return robot_T_lidar_; }

        int getMapperPeriodMs() const { return mapper_period_ms_; }

        int getPlannerPeriodMs() const { return planner_period_ms_; }

        double getGoalPublishIntervalSec() const { return goal_publish_interval_sec_; }

        int getVisualizerPeriodMs() const { return visualizer_period_ms_; }

        int getVisualizerHistoryDepth() const { return visualizer_history_depth_; }

        float getMaxTraversalHeight() const { return max_traversal_height_; }

        float getMinObstacleDistance() const { return min_obstacle_distance_; }

        float getAStarHeightWeight() const { return a_star_height_weight_; }

        float getAStarDistanceWeight() const { return a_star_distance_weight_; }

        float getAStarNeighborDistanceWeight() const { return a_star_neighbor_distance_weight_; }

        int getControllerPeriodMs() const { return controller_period_ms_; }

        // DWA controller. Velocities in m/s and rad/s, accelerations in m/s^2 and rad/s^2.
        float getMinLinearVel() const { return min_linear_vel_; }

        float getMaxLinearVel() const { return max_linear_vel_; }

        float getMaxAngularVel() const { return max_angular_vel_; }

        float getMaxLinearAccel() const { return max_linear_accel_; }

        float getMaxAngularAccel() const { return max_angular_accel_; }

        float getLinearVelocityResolution() const { return linear_velocity_resolution_; }

        float getAngularVelocityResolution() const { return angular_velocity_resolution_; }

        float getDWAPlanningHorizon() const { return dwa_planning_horizon_; }

        float getGoalAchievedThreshold() const { return goal_achieved_threshold_; }

        float getLookaheadDistance() const { return lookahead_distance_; }

        double getReplanPeriodSec() const { return replan_period_sec_; }

        float getHeadingCost() const { return heading_cost_; }

        float getDistanceCost() const { return distance_cost_; }

        float getForwardCost() const { return forward_cost_; }

        // Scan matcher (Gauss–Newton on the TSDF).
        int getMaxItersScanMatch() const { return scan_match_max_iters_; }

        int getMinPtsScanMatch() const { return scan_match_min_points_; }

        float getDampingCoeffScanMatch() const { return scan_match_damping_; }

        float getConvergenceTranslationScanMatch() const { return scan_match_convergence_translation_; }

        float getConvergenceRotationScanMatch() const { return scan_match_convergence_rotation_; }


    private:
        static std::shared_ptr<Parameter> params_;
        std::string odometry_topic_;
        std::string imu_topic_;
        std::string joint_states_topic_ = "/joint_states";
        std::string left_wheel_joint_ = "wheel_left_joint";
        std::string right_wheel_joint_ = "wheel_right_joint";
        std::string pointcloud_topic_;
        std::string octree_topic_;
        std::string goal_topic_ = "/goal_pose";
        std::string cmd_vel_topic_ = "/cmd_vel";
        std::string cmd_vel_frame_ = "base_footprint";
        std::string corrected_odom_topic_ = "/odom_corrected";
        std::string corrected_odom_frame_ = "odom_corrected";
        int odom_buffer_size_ = 60;
        std::string comm_config_file_;
        float resolution_;
        float range_;
        Vec3D step_;
        int octree_depth_;
        Voxel3D map_center_;
        Vec3D map_bounds_;
        float log_odds_free_;
        float log_odds_occupied_;
        Transformation robot_T_lidar_;
        int mapper_period_ms_;
        int planner_period_ms_ = 1000;
        double goal_publish_interval_sec_ = 1.0;
        int visualizer_history_depth_;
        int visualizer_period_ms_ = 2000;

        float mahalonobis_distance_threshold_ = 2.5f;
        float point_variance_scan_ = 9.0e-6f;
        float multi_height_noise_ = 9.0e-7f;

        float robot_height_ = 0.0f;
        bool clear_robot_footprint_ = true;
        float robot_length_ = 0.281f;
        float robot_width_ = 0.306f;
        float robot_ground_clearance_ = 0.05f;

        float tsdf_truncation_distance_ = 0.2f;
        float tsdf_measurement_weight_ = 1.0f;
        float tsdf_max_weight_ = 100.0f;

        float esdf_max_distance_ = 2.0f;

        float max_traversal_height_ = 0.5f;
        float min_obstacle_distance_ = 0.5f;
        float a_star_height_weight_ = 1.0f;
        float a_star_distance_weight_ = 1.0f;
        float a_star_neighbor_distance_weight_ = 1.0f;

        int controller_period_ms_ = 100;

        // Defaults: TurtleBot3 Waffle limits.
        float min_linear_vel_ = 0.0f;
        float max_linear_vel_ = 0.26f;
        float max_angular_vel_ = 1.82f;
        float max_linear_accel_ = 2.5f;
        float max_angular_accel_ = 3.2f;
        float linear_velocity_resolution_ = 0.02f;
        float angular_velocity_resolution_ = 0.1f;
        float dwa_planning_horizon_ = 1.5f;
        float goal_achieved_threshold_ = 0.15f;
        float lookahead_distance_ = 0.6f;
        double replan_period_sec_ = 5.0;
        float heading_cost_ = 1.0f;
        float distance_cost_ = 1.0f;
        float forward_cost_ = 1.0f;

        int scan_match_max_iters_ = 10;
        int scan_match_min_points_ = 200;
        float scan_match_damping_ = 1.0e-3f;
        float scan_match_convergence_translation_ = 1.0e-3f;
        float scan_match_convergence_rotation_ = 1.0e-3f;

        void loadParameters();

        void init();

        void loadFromYAML(const std::string& filename);
};

#endif
