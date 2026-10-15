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

        std::string getPointCloudTopic() const { return pointcloud_topic_; }

        std::string getOctreeTopic() const { return octree_topic_; }

        float getResolution() const { return resolution_; }

        float getRange() const { return range_; }

        Vec3D getStep() const { return step_; }

        int getOctreeDepth() const { return octree_depth_; }

        Voxel3D getMapCenterInVoxels() const { return map_center_; }

        Vec3D getMapBounds() const { return map_bounds_; }

        float getLogOddsFree() const { return log_odds_free_; }

        float getLogOddsOccupied() const { return log_odds_occupied_; }

        Transformation getRobotToLidarTransform() const { return robot_T_lidar_; }

        int getMapperPeriodMs() const { return mapper_period_ms_; }

        int getVisualizerPeriodMs() const { return visualizer_period_ms_; }

        int getVisualizerHistoryDepth() const { return visualizer_history_depth_; }


    private:
        static std::shared_ptr<Parameter> params_;
        std::string odometry_topic_;
        std::string imu_topic_;
        std::string pointcloud_topic_;
        std::string octree_topic_;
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
        int visualizer_history_depth_;
        int visualizer_period_ms_ = 2000;

        void loadParameters();

        void init();

        void loadFromYAML(const std::string& filename);
};

#endif
