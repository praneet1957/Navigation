#ifndef DWA
#define DWA

#include "baseController.h"
#include "profiler.h"
#include <queue>
#include <vector>
#include <cmath>
#include <unordered_map>
#include <mutex>
#include <limits>
#include <algorithm>

class DWAController : public BaseController {
    public:
        DWAController();

        void computeControl(const Transformation& world_T_robot, const Twist& robot_twist) override;

        ~DWAController() override = default;

        void setPath(const std::vector<VoxelKey>& path, const SurfaceMap& surface_map) override {
            std::unique_lock<std::mutex> lk(update_mutex_);
            goal_path_ = {};
            surface_map_ = surface_map;
            for (const auto& key : path) {
                goal_path_.push(key);
            }
            // Start on the first waypoint; otherwise current_goal_ is the default (0,0,0) key.
            pursuing_goal_ = !goal_path_.empty();
            if (pursuing_goal_) {
                current_goal_ = goal_path_.front();
                goal_path_.pop();
            }
        }

        static std::shared_ptr<BaseController> getInstance() {
            if (controller_ == nullptr) {
                controller_ = std::make_shared<DWAController>();
            }
            return controller_;
        }

        bool isRunning() override { return pursuing_goal_; }

        void getCommands(float& linear_velocity, float& angular_velocity) override {
            linear_velocity  = desired_linear_vel_;
            angular_velocity = desired_angular_vel_;
        }

        void stop() override {
            goal_path_ = {};
        }

    private:
        std::shared_ptr<Parameter> params_;

        std::shared_ptr<Profiler> profiler_ = Profiler::getInstance();

        std::queue<VoxelKey> goal_path_;

        // True when the robot is within threshold (m, Euclidean in x-y) of goal.
        bool isGoalAchieved(VoxelKey& goal, const Transformation& world_T_robot, float threshold);

        float lookahead_distance_ = 0.6f;

        bool computeVelocityBounds(const SurfaceMap& surface_map, const Transformation& world_T_robot,
                                   const float& dt, const Twist& robot_twist,
                                   std::pair<float,float>& v_bound, std::pair<float,float>& w_bound);

        bool obtainOptimalVelocityPair(const SurfaceMap& surface_map, const Transformation& world_T_robot,
                                       std::pair<float,float>& v_bound, std::pair<float,float>& w_bound,
                                       float& v_optimal, float& w_optimal);

        // alignment: cos of the current heading error to the target, clamped to [0, 1]; scales the speed reward.
        void calculateCostFunction(const float& v, const float& min_distance, const float& heading,
                                   const float& alignment, float& cost);

        void simulateTraj(float v_lin, float v_ang, float t_horizon, const Transformation& world_T_robot,
                          std::vector<Eigen::Vector3f>& traj);

        bool isPathHittingObstacle(const std::vector<Eigen::Vector3f>& traj, const SurfaceMap& surface_map,
                                   float& lowest_dist_to_obs);

        // Velocity sampling resolution (m/s, rad/s).
        float dv_ = 0.05f;
        float dw_ = 0.1f;

        // Cost weights.
        float heading_cost_  = 1.0f;
        float distance_cost_ = 1.0f;
        float forward_cost_  = 1.0f;

        VoxelKey current_goal_;
        SurfaceMap surface_map_;
        std::mutex update_mutex_;

        bool pursuing_goal_ = false;

        float desired_linear_vel_ = 0.0; 

        float desired_angular_vel_= 0.0;

        float a_lin_max_;

        float a_ang_max_;


};

#endif